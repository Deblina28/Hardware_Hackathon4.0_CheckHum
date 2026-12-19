/* Machine-health controller; numerical windows and peripheral seams are portable. */
#include "imu_stream.h"
#include "imu_platform.h"
#include "health_port.h"
#include "health_window.h"
#include "health_packets.h"
#include "health_ble.h"
#include "health_diagnostics.h"
#include "mic_capture.h"
#include "temp_capture.h"
#include "current_capture.h"
#include "app_config.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
static health_window_t health;
static int16_t vibration[VIB_N*3];
static int32_t audio[MIC_N];
static float currents[600];
static size_t audio_count,current_count;
static bool csv,mic_ok,probe_ok,current_ok;
static bool mic_alive=true,current_seen;
static float probe=NAN;
static uint8_t flags;
static float live_vib,live_cur,live_temp;
static detector_config_t config;
static uint32_t audio_epoch;
static mpu_io_t clock_io;
/* USB driver copies a whole bounded record or rejects it without waiting. */
static void print_line(const char *line){(void)imu_platform_send(line,strlen(line));}
static bool save_baseline(const float *m,const float *s,void *context)
{
    (void)context;bool ok=health_port_baseline(1,(float *)m,(float *)s);
    print_line(ok?"# baseline saved to flash\n":"# ERROR: baseline save failed\n");return ok;
}
static void csv_header(void)
{
    print_line("win,state,health,top,hint,ttl_h,vib_rms_g,vib_peak_g,vib_crest,vib_kurt,rot_hz,vib_1x_g,vib_2x_g,vib_hf_g,snd_rms_dbfs,snd_lo_db,snd_mid_db,snd_hi_db,snd_centroid_hz,snd_bpf_db,cur_rms_a,cur_thd,cur_crest,temp_motor_c,temp_rise_c,z_vib_rms_g,z_vib_peak_g,z_vib_crest,z_vib_kurt,z_vib_1x_g,z_vib_2x_g,z_vib_hf_g,z_snd_rms_dbfs,z_snd_lo_db,z_snd_mid_db,z_snd_hi_db,z_snd_centroid_hz,z_snd_bpf_db,z_cur_rms_a,z_cur_thd,z_cur_crest,z_temp_motor_c,z_temp_rise_c,acs_out_mv,flags\n");
}
static void command(char *line)
{
    while(isspace((unsigned char)*line)){++line;}size_t n=strlen(line);while(n>0&&isspace((unsigned char)line[n-1U])){line[--n]=0;}if(n==0){return;}
    char text[384];current_snapshot_t cur=current_capture_snapshot();
    if(strcmp(line,"test")==0||strcmp(line,"selftest")==0){health_diagnostic_test(detector_learning(&health.detector),health.detector.n_learn,config.learn_windows);if(csv){csv_header();}}
    else if(strcmp(line,"adc")==0){diagnostic_adc_t measured;if(!health_diagnostic_adc(&measured,true)){print_line("# adc FAILED: owner or calibrated read unavailable\n");}}
    else if(strcmp(line,"scan")==0||strcmp(line,"i2cbb")==0){if(!health_diagnostic_i2c(strcmp(line,"i2cbb")==0)){print_line("# I2C diagnostic or restore failed\n");}}
    else if(strcmp(line,"mic")==0||strcmp(line,"micscan")==0||strcmp(line,"micoff")==0||strcmp(line,"micon")==0){char detail[512];unsigned mode=strcmp(line,"mic")==0?1U:strcmp(line,"micscan")==0?2U:strcmp(line,"micoff")==0?3U:4U;diagnostic_grade_t grade=health_diagnostic_mic(mode,detail,sizeof(detail));print_line(detail);if(mode==3U&&grade==DIAG_PASS){mic_ok=false;}else if(mode==4U||mode==1U||mode==2U){mic_ok=grade==DIAG_PASS;}}
    else if(strcmp(line,"mpu")==0){diagnostic_mpu_t r={0};if(health_diagnostic_mpu(&r,false)){(void)snprintf(text,sizeof(text),"# mpu read 14 B | WHO_AM_I 0x%02X | PWR 0x%02X | accel %d %d %d (= %.2f %.2f %.2f g) | die %.1f C | FIFO %u B | ring last %d %d %d, total %u | live vib %.4f g\n",r.id,r.power,r.accel[0],r.accel[1],r.accel[2],(double)r.accel[0]/8192,(double)r.accel[1]/8192,(double)r.accel[2]/8192,(double)r.die,r.fifo,r.last[0],r.last[1],r.last[2],r.total,(double)live_vib);print_line(text);}else{print_line("# mpu read 0 B: diagnostic or restore failed\n");}}
    else if(strcmp(line,"learn")==0){
        bool cleared=health_port_baseline(0,NULL,NULL);unsigned windows=health.windows;
        (void)health_window_begin(&health,&config);health.windows=windows;
        print_line(cleared?"# relearn: baseline cleared, LEARNING\n":"# ERROR: baseline erase failed; in-memory relearn started\n");
    }else if(strcmp(line,"zero")==0){current_capture_zero();}
    else if(strcmp(line,"csv")==0){csv=!csv;print_line(csv?"# output: CSV (send csv again for readable lines)\n":"# output: readable lines\n");if(csv){csv_header();}}
    else if(strcmp(line,"status")==0){
        (void)snprintf(text,sizeof(text),"# mpu %d mic %d probe %d acs712 %d ble %d | %s learn %u/%u | %.3f A (OUT %.0f mV, zero %.0f mV)%s | %.2f C%s\n",health_port_mpu(),mic_ok&&mic_alive,probe_ok,current_ok,health_ble_advertising(),detector_state_name(health.output.state),detector_learn_count(&health.detector),config.learn_windows,(double)cur.ma/1000,(double)cur.out_mv,(double)cur.zero_mv,cur.off?" RIG OFF":"",(double)probe,health.jam?" JAM":"");print_line(text);
    }else{print_line("# commands: test | learn | zero (rig on, motor unplugged from J4) | status | adc | csv | mpu | mic | micscan | scan\n");}
}
static void commands(void)
{
    static char line[96];static size_t count;static bool overflow;
    char byte;for(unsigned i=0;i<256U&&imu_platform_command(&byte);++i){
        if(byte=='\r'||byte=='\n'){if(overflow){print_line("# commands: test | learn | zero (rig on, motor unplugged from J4) | status | adc | csv | mpu | mic | micscan | scan\n");}else{line[count]=0;command(line);}count=0;overflow=false;}
        else if(!overflow){if(count+1U<sizeof(line)){line[count++]=byte;}else{overflow=true;}}
    }
}
static void end_window(void)
{
    size_t n=health_port_vibration(vibration,VIB_N);float die=health_port_die();
    bool alive=false;for(size_t i=0;i<audio_count;++i){if(audio[i]!=0){alive=true;break;}}
    if(audio_count>=1024U){if(alive!=mic_alive){print_line(alive?"# mic is sending sound again (relearn if this happens after learning)\n":"# mic sends only zeros: sound features off (check the mic module)\n");}mic_alive=alive;}
    if(!health_window_end(&health,n==VIB_N?vibration:NULL,n,audio,audio_count,currents,current_count,probe,die,save_baseline,NULL)){print_line("# ERROR: window evaluation or baseline persistence failed\n");}
    char text[2048];detector_output_t *out=&health.output;float *x=health.features;current_snapshot_t cur=current_capture_snapshot();
    if(csv){
        int offset=snprintf(text,sizeof(text),"%u,%s,%u,%s,%s,%.2f",health.windows,detector_state_name(out->state),out->health,out->top<0?"-":features_names[out->top],out->top<0?"-":detector_hint((unsigned)out->top),out->ttl_h);
        if(offset<0){return;}size_t used=(size_t)offset;
        for(unsigned i=0;i<19U&&used<sizeof(text);++i){int length=snprintf(text+used,sizeof(text)-used,",%.5g",(double)x[i]);if(length<0||(size_t)length>=sizeof(text)-used){return;}used+=(size_t)length;}
        for(unsigned i=0;i<19U&&used<sizeof(text);++i){if(i==4U){continue;}int length=snprintf(text+used,sizeof(text)-used,",%.2f",(double)out->z[i]);if(length<0||(size_t)length>=sizeof(text)-used){return;}used+=(size_t)length;}
        if(used<sizeof(text)){(void)snprintf(text+used,sizeof(text)-used,",%.0f,%u\n",(double)cur.out_mv,(unsigned)flags);}print_line(text);
    }else{
        char sound[48],current[48],state[48];if(x[8]<=-149){strcpy(sound,"no mic");}else{(void)snprintf(sound,sizeof(sound),"%.1f dBFS",(double)x[8]);}
        if(!current_ok||cur.off){strcpy(current,"rig off");}else{(void)snprintf(current,sizeof(current),"%.3f A",(double)x[14]);}
        if(out->state==DETECTOR_LEARNING){(void)snprintf(state,sizeof(state),"LEARNING %u/%u",health.detector.n_learn,config.learn_windows);}else{(void)snprintf(state,sizeof(state),"%s",detector_state_name(out->state));}
        int length=snprintf(text,sizeof(text),"# window %3lu | vib %.4f g @ %.1f Hz | sound %s | current %s | motor %.2f C | %-14s health %3d%%",(unsigned long)health.windows,(double)x[0],(double)x[4],sound,current,(double)x[17],state,(int)out->health);
        if(length>0&&(size_t)length<sizeof(text)){size_t used=(size_t)length;if((out->state==DETECTOR_DRIFT||out->state==DETECTOR_ALERT)&&out->top>=0){(void)snprintf(text+used,sizeof(text)-used," | top: %s (z %.1f) -> %s\n",features_names[out->top],(double)out->z[out->top],detector_hint((unsigned)out->top));}else{(void)snprintf(text+used,sizeof(text)-used,"\n");}print_line(text);}
    }
    flags=(uint8_t)((out->mode?1:0)|(health.jam?2:0)|(cur.off?4:0)|(current_ok&&!cur.off?8:0)|(current_ok?16:0)|(health_port_mpu()?32:0)|(mic_ok&&mic_alive?64:0)|(probe_ok?128:0));
    uint8_t packet[HEALTH_STATUS_BYTES];health_pack_status(packet,out,x,flags,(uint16_t)health.detector.n_learn,(uint16_t)config.learn_windows,health.windows,(float)cur.out_mv);health_ble_publish(true,packet);
    audio_count=0;current_count=0;
}
static void run_health(void)
{
    clock_io=imu_platform_io();mic_ok=mic_capture_start();bool temp_ok=temp_capture_start();current_ok=current_capture_start();bool mpu_started=health_port_start();
    config=detector_defaults();config.win_s=WIN_S;config.learn_windows=LEARN_WINDOWS;config.exact_windows=EXACT_WINDOWS;config.tau=DET_TAU;config.slope_every=DET_SLOPE_EVERY;config.drift_ttl_h=DET_TTL_H;config.has_current=current_ok;
    (void)health_window_begin(&health,&config);float m[19],s[19];bool restored=health_port_baseline(-1,m,s)&&detector_set_baseline(&health.detector,m,s);if(restored){health.output=health.detector.output;}
    uint64_t boot_wait=clock_io.now_us();
    bool probe_answered=false;
    while((mpu_started&&!health_port_initial_done())||(temp_ok&&!probe_answered&&clock_io.now_us()-boot_wait<1500000ULL)){
        temp_reading_t first;
        if(temp_capture_pop(&first)){probe_ok=first.raw!=TEMP_INVALID;if(probe_ok){probe=(float)first.raw/16;probe_answered=true;}}
        clock_io.yield_tick();
    }
    char text[512];current_snapshot_t cur=current_capture_snapshot();
    (void)snprintf(text,sizeof(text),"# machine_health | MPU-6050 %s | mic %s | DS18B20 %s | ACS712 %s (zero %.0f mV) | baseline %s\n",mpu_started&&health_port_mpu()?"ok":"MISSING",mic_ok?"ok":"MISSING",(probe_answered||temp_capture_present())?"ok":"MISSING",current_ok?"on":"off",(double)cur.zero_mv,restored?"restored from flash (send 'learn' to relearn)":"none, LEARNING");/* Summary printed immediately before boot self-test below. */
    uint8_t initial_status[HEALTH_STATUS_BYTES];health_pack_status(initial_status,&health.output,health.features,flags,(uint16_t)health.detector.n_learn,(uint16_t)config.learn_windows,0,(float)cur.out_mv);health_ble_publish(true,initial_status);
    float initial_values[5]={0,NAN,(float)cur.out_mv,NAN,0};uint8_t initial_live[HEALTH_LIVE_BYTES];health_pack_live(initial_live,(uint8_t)health.output.state,flags,initial_values);health_ble_publish(false,initial_live);
    bool ble_started=health_ble_start(),ble_announced=false;
    if(!ble_started){print_line("# BLE init failed\n");}
    if(ble_started){uint64_t wait=clock_io.now_us();while(!health_ble_advertising()&&clock_io.now_us()-wait<2000000ULL){clock_io.yield_tick();}}
    print_line(text);health_diagnostic_test(detector_learning(&health.detector),health.detector.n_learn,config.learn_windows);
    print_line("# type 'test' to run the self-test again, 'csv' for CSV output. One line every 10 s:\n");
    uint64_t start=clock_io.now_us(),live_time=start;bool collecting=false;
    for(;;){
        if(ble_started&&!ble_announced&&health_ble_advertising()){(void)snprintf(text,sizeof(text),"# BLE advertising as %s\n",health_ble_name());print_line(text);ble_announced=true;}
        uint8_t ctrl=health_ble_command();if(ctrl==1U){char learn[]="learn";command(learn);}else if(ctrl==4U){char zero[]="zero";command(zero);}
        commands();uint64_t now=clock_io.now_us();
        mic_packet_t mic;bool halfway=now-start>=(uint64_t)(WIN_S*500000.0);
        if(halfway&&!collecting){while(mic_capture_pop(&mic)){}audio_epoch=(uint32_t)now;collecting=true;}
        while(mic_capture_pop(&mic)){if(collecting&&(uint32_t)(mic.t0_us-audio_epoch)<0x80000000U){for(size_t i=0;i<MIC_PKT_SAMPLES&&audio_count<MIC_N;++i){audio[audio_count++]=mic.samples[i];}}}
        temp_reading_t reading;if(temp_capture_pop(&reading)){probe_ok=reading.raw!=TEMP_INVALID;if(probe_ok){probe=(float)reading.raw/16;}}
        current_block_t block;while(current_capture_pop(&block)){current_seen=true;if((uint32_t)(block.t_us-(uint32_t)start)>=0x80000000U){continue;}for(size_t i=0;i<APP_CUR_SAMPLES&&current_count<600U;++i){currents[current_count++]=block.amps[i];}}
        current_zero_result_t result;if(current_capture_zero_result(&result)){if(result.saved){(void)snprintf(text,sizeof(text),"# current zero set to %.1f mV and saved\n",(double)result.mv);}else{(void)snprintf(text,sizeof(text),"# zero refused: OUT = %.0f mV (expect ~2500 with the rig on and the motor unplugged)\n",(double)result.mv);}print_line(text);}
        if(now-live_time>=LIVE_PERIOD_MS*1000ULL){live_time=now;
            size_t live_n=health_port_vibration(vibration,500U);double sum[3]={0},squares[3]={0},variance=0;
            for(size_t i=0;i<live_n;++i){for(size_t a=0;a<3U;++a){double value=vibration[i*3U+a];sum[a]+=value;squares[a]+=value*value;}}
            if(live_n>0U){for(size_t a=0;a<3U;++a){variance+=fmax(0,squares[a]/(double)live_n-pow(sum[a]/(double)live_n,2));}}
            live_vib=(float)(sqrt(variance)/8192);live_temp=probe;
            cur=current_capture_snapshot();live_cur=(float)cur.ma/1000;
            (void)live_vib;(void)live_temp;(void)live_cur;bool previous=health.jam;(void)health_window_live(&health,current_ok,cur.off,(float)cur.ma/1000);if(previous!=health.jam){double running=detector_has_baseline(&health.detector)?health.detector.median[14]:0,limit=running>.03?JAM_K*running:JAM_ABS_A;if(health.jam){(void)snprintf(text,sizeof(text),"# JAM: %.2f A for 2000 ms (limit %.2f A)\n",(double)cur.ma/1000,limit);print_line(text);}else{print_line("# JAM cleared\n");}}
            flags=(uint8_t)((health.output.mode?1:0)|(health.jam?2:0)|(cur.off?4:0)|(current_ok&&!cur.off?8:0)|(current_ok?16:0)|(health_port_mpu()?32:0)|(mic_ok&&mic_alive?64:0)|(probe_ok?128:0));health_port_led(health.output.state,health.jam);
            float values[5]={live_vib,current_ok&&current_seen?live_cur:NAN,(float)cur.out_mv,live_temp,health.features[4]};
            uint8_t live_packet[HEALTH_LIVE_BYTES];health_pack_live(live_packet,(uint8_t)health.output.state,flags,values);health_ble_publish(false,live_packet);
        }
        if(now-start>=(uint64_t)(WIN_S*1000000.0)){end_window();start+=(uint64_t)(WIN_S*1000000.0);if(clock_io.now_us()-start>=(uint64_t)(WIN_S*1000000.0)){print_line("# ERROR: missed window deadline\n");start=clock_io.now_us();}collecting=false;}
        clock_io.yield_tick();
    }
}
bool imu_stream_start(void){return imu_platform_launch(run_health);}
