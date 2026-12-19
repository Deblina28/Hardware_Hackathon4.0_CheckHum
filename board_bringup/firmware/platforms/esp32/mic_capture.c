/* ICS-43434 RX owner. No USB or BLE access from capture task. */
#include "mic_capture.h"
#include "board.h"
#include "health_diagnostics.h"
#include "diagnostic_gate.h"
#include "imu_platform.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static diagnostic_gate_t mic_gate;
static atomic_bool clocks_running;
#include "mic_decimate.h"
#include "driver/gpio.h"

#include <stdatomic.h>
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
static i2s_chan_handle_t channel;
static QueueHandle_t packets;
static atomic_uint queued_count, drop_count;
static atomic_bool live, zero_window;
/* Drain precisely8000 initial frames so DMA backlog is discarded, not replayed. */
static void capture_task(void *argument)
{
    (void)argument;atomic_store(&mic_gate.started,true);
    uint32_t raw[MIC_PKT_SAMPLES];
    uint64_t discarded=0;
    const uint64_t settle_frames=(uint64_t)MIC_I2S_HZ*MIC_SETTLE_MS/1000U;
    while (discarded < settle_frames) {
        size_t frames=(size_t)(settle_frames-discarded);
        if (frames > MIC_PKT_SAMPLES) { frames=MIC_PKT_SAMPLES; }
        size_t bytes=0;
        esp_err_t result=i2s_channel_read(channel,raw,frames*sizeof(raw[0]),&bytes,APP_MIC_READ_TIMEOUT_MS);
        discarded+=bytes/sizeof(raw[0]);
        if ((result != ESP_OK) && (bytes == 0U)) { vTaskDelay(1U); }
    }
    uint64_t start_us=(uint64_t)esp_timer_get_time();
    uint64_t frames=0;
    uint16_t sequence=0;
    bool gap=true;
    mic_decimator_t decimator={0};
    uint32_t zeros=0;
    mic_packet_t packet={0};
    size_t filled=0;
    for (;;) {
        if(diagnostic_gate_poll(&mic_gate)){filled=0;decimator.pending=false;gap=true;frames=0;start_us=(uint64_t)esp_timer_get_time();}
        if(!atomic_load(&clocks_running)){vTaskDelay(1);continue;}
        size_t bytes=0;
        esp_err_t result=i2s_channel_read(channel,raw,sizeof(raw),&bytes,APP_MIC_READ_TIMEOUT_MS);
        const uint64_t packet_start=frames;
        int32_t converted[MIC_PKT_SAMPLES];
        size_t produced=0;
        for (size_t i=0;i<bytes/sizeof(raw[0]);++i) {
            int32_t sample;
            if (mic_decimate24(&decimator,raw[i],&sample)) {
                converted[produced++]=sample;
                if (sample != 0) { zeros=0;atomic_store(&zero_window,false);atomic_store(&live,true); }
                else { if (zeros < MIC_RATE_HZ) { ++zeros; } if (zeros >= MIC_RATE_HZ) { atomic_store(&live,false);atomic_store(&zero_window,true); } }
            }
        }
        frames+=produced;
        if ((result != ESP_OK) || (bytes != sizeof(raw)) || (produced != MIC_PKT_SAMPLES/2U)) {
            gap=true;filled=0;
            if (bytes == 0U) { vTaskDelay(1U); }
            continue;
        }
        if (filled == 0U) { packet.t0_us=(uint32_t)(start_us+packet_start*1000000ULL/MIC_RATE_HZ); }
        for (size_t i=0;i<produced;++i) { packet.samples[filled++]=converted[i]; }
        if (filled < MIC_PKT_SAMPLES) { continue; }
        filled=0;packet.seq=sequence++;packet.flags=gap ? FLAG_GAP : 0;
        if (xQueueSend(packets,&packet,0) == pdTRUE) {
            atomic_fetch_add(&queued_count,1U); gap=false;
        } else { atomic_fetch_add(&drop_count,1U); gap=true; }
    }
}
bool mic_capture_start(void)
{
    if (packets != NULL) { return false; }
    packets=xQueueCreate(APP_MIC_QUEUE_PACKETS,sizeof(mic_packet_t));
    if (packets == NULL) { return false; }
    i2s_chan_config_t config=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO,I2S_ROLE_MASTER);
    config.dma_desc_num=8;
    config.dma_frame_num=MIC_PKT_SAMPLES;
    if (i2s_new_channel(&config,NULL,&channel) != ESP_OK) { goto fail; }
    i2s_std_config_t standard={
        .clk_cfg=I2S_STD_CLK_DEFAULT_CONFIG(MIC_I2S_HZ),
        .slot_cfg=I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,I2S_SLOT_MODE_MONO),
        .gpio_cfg={.mclk=I2S_GPIO_UNUSED,.bclk=BOARD_I2S_SCK_GPIO,
                   .ws=BOARD_I2S_WS_GPIO,.dout=I2S_GPIO_UNUSED,.din=BOARD_I2S_SD_GPIO}
    };
    standard.slot_cfg.slot_mask=I2S_STD_SLOT_LEFT;
    if (i2s_channel_init_std_mode(channel,&standard) != ESP_OK) { goto fail; }
    if (i2s_channel_enable(channel) != ESP_OK) { goto fail; }
    if (gpio_pulldown_en(BOARD_I2S_SD_GPIO) != ESP_OK) {
        if (i2s_channel_disable(channel) != ESP_OK) { return false; }
        goto fail;
    }
    atomic_store(&clocks_running,true);
    if (xTaskCreatePinnedToCore(capture_task,"mic",APP_MIC_STACK_BYTES,NULL,10U,NULL,0) != pdPASS) {
        if (i2s_channel_disable(channel) != ESP_OK) { return false; }
        goto fail;
    }
    return true;
fail:
    if (channel != NULL) {
        if (i2s_del_channel(channel) != ESP_OK) { return false; }
        channel=NULL;
    }
    vQueueDelete(packets); packets=NULL;
    return false;
}
/* Reconfigure only while worker acknowledged quiescence. */
static bool diagnostic_config(bool stereo,int sck,int ws,int sd)
{
    if(atomic_load(&clocks_running)){if(i2s_channel_disable(channel)!=ESP_OK){return false;}atomic_store(&clocks_running,false);}
    i2s_std_slot_config_t slots=I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,I2S_SLOT_MODE_MONO);
    slots.slot_mode=stereo?I2S_SLOT_MODE_STEREO:I2S_SLOT_MODE_MONO;slots.slot_mask=stereo?I2S_STD_SLOT_BOTH:I2S_STD_SLOT_LEFT;
    i2s_std_gpio_config_t pins={.mclk=I2S_GPIO_UNUSED,.bclk=sck,.ws=ws,.dout=I2S_GPIO_UNUSED,.din=sd};
    if(i2s_channel_reconfig_std_slot(channel,&slots)!=ESP_OK||i2s_channel_reconfig_std_gpio(channel,&pins)!=ESP_OK||i2s_channel_enable(channel)!=ESP_OK){return false;}
    atomic_store(&clocks_running,true);return gpio_pulldown_en(sd)==ESP_OK;
}
static uint32_t diagnostic_raw[2048];
static size_t diagnostic_read(unsigned discard_ms,size_t target)
{
    uint32_t discard[112];size_t bytes=0;int64_t start=esp_timer_get_time();
    while(esp_timer_get_time()-start<(int64_t)discard_ms*1000){esp_err_t result=i2s_channel_read(channel,discard,sizeof(discard),&bytes,30);if(result!=ESP_OK&&bytes==0){vTaskDelay(1);}}
    size_t used=0;start=esp_timer_get_time();while(used<target&&esp_timer_get_time()-start<300000){bytes=0;esp_err_t result=i2s_channel_read(channel,diagnostic_raw+used,(target-used)*4U,&bytes,30);used+=bytes/4U;if(result!=ESP_OK&&bytes==0){vTaskDelay(1);}}return used;
}
static int32_t signed24(uint32_t slot){uint32_t v=slot>>8;return v<=0x7fffffU?(int32_t)v:(int32_t)v-16777216;}
static void channel_stats(size_t words,unsigned channel_index,unsigned skip,char *text,size_t capacity)
{
    size_t n=0,nz=0;int32_t minimum=INT32_MAX,maximum=INT32_MIN;double sum=0,squares=0;
    for(size_t i=skip*2U+channel_index;i<words;i+=2U){int32_t v=signed24(diagnostic_raw[i]);++n;if(v!=0){++nz;}if(v<minimum){minimum=v;}if(v>maximum){maximum=v;}sum+=v;squares+=(double)v*v;}
    double mean=n?sum/(double)n:0,std=n?sqrt(fmax(0,squares/(double)n-mean*mean)):0;
    (void)snprintf(text,capacity,"%zu samples, %zu non-zero, min %ld max %ld mean %.0f std %.0f",n,nz,(long)(n?minimum:0),(long)(n?maximum:0),mean,std);
}
diagnostic_grade_t health_diagnostic_mic(unsigned mode,char *detail,size_t capacity)
{
    if(detail==NULL||capacity==0U){return DIAG_FAIL;}if(!diagnostic_gate_take(&mic_gate)){(void)snprintf(detail,capacity,"I2S driver did not start");return DIAG_FAIL;}
    bool running=atomic_load(&clocks_running),ok=true;diagnostic_grade_t grade=DIAG_FAIL;char line[512];
    if(mode==3U){if(running){ok=i2s_channel_disable(channel)==ESP_OK;}if(ok){atomic_store(&clocks_running,false);ok=gpio_set_direction(APP_I2S_SCK_GPIO,GPIO_MODE_INPUT)==ESP_OK&&gpio_set_direction(APP_I2S_WS_GPIO,GPIO_MODE_INPUT)==ESP_OK&&gpio_pulldown_en(APP_I2S_SCK_GPIO)==ESP_OK&&gpio_pulldown_en(APP_I2S_WS_GPIO)==ESP_OK;}(void)snprintf(detail,capacity,ok?"# mic clocks stopped (send micon to restart)\n":"# mic clocks stop FAILED\n");diagnostic_gate_release(&mic_gate);return ok?DIAG_PASS:DIAG_FAIL;}
    if(mode==0U&&!running){(void)snprintf(detail,capacity,"I2S driver did not start");diagnostic_gate_release(&mic_gate);return DIAG_FAIL;}
    if(mode==0U){size_t n=diagnostic_read(60,2048),nz=0;double sum=0,squares=0;for(size_t i=0;i<n;++i){int32_t v=signed24(diagnostic_raw[i]);if(v!=0){++nz;}sum+=v;squares+=(double)v*v;}double mean=n?sum/(double)n:0,rms=n?sqrt(fmax(0,squares/(double)n-mean*mean)):0;
        if(n==0||nz*2U<n){(void)snprintf(detail,capacity,"only zeros (%zu of %zu samples): mic not powered or faulty (SCK IO%d, WS IO%d, SD IO%d)",nz,n,APP_I2S_SCK_GPIO,APP_I2S_WS_GPIO,APP_I2S_SD_GPIO);}
        else if(rms<2){(void)snprintf(detail,capacity,"data line stuck at one value (%.0f): check mic VCC, GND, L/R to GND and SD on IO%d",mean,APP_I2S_SD_GPIO);}
        else{grade=DIAG_PASS;(void)snprintf(detail,capacity,"%zu samples at %d Hz | sound level %.1f dBFS (clap and run 'test' again)",n,MIC_I2S_HZ,20*log10(rms/8388608));}
    }else if(mode==1U||mode==2U){static const unsigned permutations[6][3]={{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};int pins[3]={APP_I2S_SCK_GPIO,APP_I2S_SD_GPIO,APP_I2S_WS_GPIO};
        for(unsigned p=0;p<(mode==2U?6U:1U);++p){int sck=pins[permutations[p][0]],sd=pins[permutations[p][1]],ws=pins[permutations[p][2]];if(!diagnostic_config(true,sck,ws,sd)){ok=false;break;}size_t words=diagnostic_read(400,2048);char left[160],right[160];channel_stats(words,0,mode==2U?128U:64U,left,sizeof(left));channel_stats(words,1,mode==2U?128U:64U,right,sizeof(right));
            if(mode==2U){(void)snprintf(line,sizeof(line),"# SCK=IO%d WS=IO%d SD=IO%d : L %s R %s\n",sck,ws,sd,left,right);(void)imu_platform_send(line,strlen(line));}
            else{(void)snprintf(line,sizeof(line),"# mic LEFT channel: %s\n# mic RIGHT channel: %s\n# (i2s %s; firmware listens on LEFT, which needs mic L/R tied to GND)\n",left,right,words?"ok":"FAILED");(void)imu_platform_send(line,strlen(line));}
        }
        if(mode==1U&&atomic_load(&clocks_running)){ok=(i2s_channel_disable(channel)==ESP_OK)&&ok;atomic_store(&clocks_running,false);ok=(gpio_set_direction(APP_I2S_SD_GPIO,GPIO_MODE_INPUT)==ESP_OK)&&ok;ok=(gpio_set_pull_mode(APP_I2S_SD_GPIO,GPIO_PULLUP_ONLY)==ESP_OK)&&ok;vTaskDelay(pdMS_TO_TICKS(5)+1);int up=gpio_get_level(APP_I2S_SD_GPIO);ok=(gpio_set_pull_mode(APP_I2S_SD_GPIO,GPIO_PULLDOWN_ONLY)==ESP_OK)&&ok;vTaskDelay(pdMS_TO_TICKS(5)+1);int down=gpio_get_level(APP_I2S_SD_GPIO);(void)snprintf(line,sizeof(line),"# SD (IO%d) with pull-up %d, with pull-down %d -> %s\n",APP_I2S_SD_GPIO,up,down,diagnostic_sd_text(up,down));(void)imu_platform_send(line,strlen(line));}
    }
    bool restored=diagnostic_config(false,APP_I2S_SCK_GPIO,APP_I2S_WS_GPIO,APP_I2S_SD_GPIO);if(packets!=NULL){if(xQueueReset(packets)!=pdPASS){ok=false;}}atomic_store(&live,false);
    if(mode!=0U){grade=ok&&restored?DIAG_PASS:DIAG_FAIL;(void)snprintf(detail,capacity,"# mic clocks %s\n",restored?"running":"FAILED");}else if(!restored){grade=DIAG_FAIL;(void)snprintf(detail,capacity,"I2S normal configuration restore failed");}
    diagnostic_gate_release(&mic_gate);return grade;
}
bool mic_capture_pop(mic_packet_t *packet)
{
    return (packets != NULL) && (packet != NULL) && (xQueueReceive(packets,packet,0) == pdTRUE);
}
uint32_t mic_capture_packets(void) { return atomic_load(&queued_count); }
bool mic_capture_zero_window(void) { return atomic_load(&zero_window); }
bool mic_capture_live(void) { return atomic_load(&live); }
uint32_t mic_capture_drops(void) { return atomic_load(&drop_count); }
