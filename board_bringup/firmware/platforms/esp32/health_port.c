/* MPU sole I2C owner, snapshot ring, baseline NVS and independent LED scheduling. */
#include "health_port.h"
#include "imu_platform.h"
#include "board.h"
#include "app_config.h"
#include "health_diagnostics.h"
#include "diagnostic_gate.h"
static diagnostic_gate_t mpu_gate,led_gate;
static unsigned lifetime;
#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "nvs.h"
#include "esp_rom_sys.h"
#include <stdio.h>
#include "nvs_flash.h"
static int16_t ring[VIB_N][3];
static size_t head,used;
static SemaphoreHandle_t lock;
static atomic_bool available, initial_attempts_done;
static float die_c=NAN;
static atomic_uint led_state;
static mpu_t sensor;
/* SDK reads execute only on this acquisition worker, never on the analysis task. */
static void acquire(void *arg)
{
    (void)arg;atomic_store(&mpu_gate.started,true);mpu_io_t io=imu_platform_io();uint64_t retry=0,die_time=0;unsigned attempts=0;bool previously_missing=false;
    for(;;){
        if(diagnostic_gate_poll(&mpu_gate)){sensor.empty_since=io.now_us();retry=0;}
        uint64_t now=io.now_us();
        if(!atomic_load(&available)){
            if(now<retry){vTaskDelay(1);continue;}
            bool ok=imu_platform_recover()&&mpu_begin(&sensor,&io)&&mpu_start(&sensor);
            if(!ok){++attempts;if(attempts>=3U){previously_missing=true;atomic_store(&initial_attempts_done,true);}retry=io.now_us()+(attempts<3U?50000ULL:5000000ULL);continue;}
            atomic_store(&available,true);atomic_store(&initial_attempts_done,true);sensor.count_failures=0;
            if(xSemaphoreTake(lock,portMAX_DELAY)==pdTRUE){used=0;xSemaphoreGive(lock);}
            if(previously_missing){static const char message[]="# MPU-6050 found again\n";(void)imu_platform_send(message,sizeof(message)-1U);}
            previously_missing=false;
        }
        mpu_block_t block;mpu_result_t result=mpu_read_block(&sensor,&block,0);
        if(result==MPU_OK){
            if(xSemaphoreTake(lock,portMAX_DELAY)==pdTRUE){for(size_t i=0;i<IMU_PKT_SAMPLES;++i){for(size_t a=0;a<3U;++a){ring[head][a]=block.axes[i][a];}head=(head+1U)%VIB_N;if(used<VIB_N){++used;}++lifetime;}xSemaphoreGive(lock);}
        }else if(sensor.count_failures>=20U||result==MPU_EMPTY){
            const char *message=result==MPU_EMPTY?"# MPU-6050 sends no samples, re-initialising\n":"# MPU-6050 stopped answering, will retry\n";
            (void)imu_platform_send(message,strlen(message));atomic_store(&available,false);previously_missing=true;retry=io.now_us()+(result==MPU_EMPTY?0:5000000ULL);attempts=3;
        }
        if(now-die_time>=1000000ULL){uint8_t bytes[2];float value=NAN;if(io.read(0x41,bytes,2)){uint16_t bits=(uint16_t)(((uint16_t)bytes[0]<<8)|bytes[1]);int32_t raw=bits<=32767U?(int32_t)bits:(int32_t)bits-65536;value=(float)raw/340.0F+36.53F;}if(xSemaphoreTake(lock,portMAX_DELAY)==pdTRUE){die_c=value;xSemaphoreGive(lock);}die_time=now;}
        vTaskDelay(1);
    }
}
/* Short independent task guarantees analysis cannot stretch LED blink periods. */
static void led_task(void *arg)
{
    (void)arg;atomic_store(&led_gate.started,true);for(;;){(void)diagnostic_gate_poll(&led_gate);unsigned state=atomic_load(&led_state);uint64_t ms=(uint64_t)esp_timer_get_time()/1000U;bool on=false;
        if((state&256U)!=0U){on=(ms/62U)%2U==0U;}else{switch(state){case DETECTOR_ALERT:on=(ms/125U)%2U==0U;break;case DETECTOR_DRIFT:on=ms%2000U<80U||(ms%2000U>=240U&&ms%2000U<320U);break;case DETECTOR_LEARNING:on=ms%1000U<500U;break;case DETECTOR_OK:on=ms%2000U<80U;break;default:break;}}
        if(gpio_set_level(APP_LED_GPIO,on?BOARD_LED_ACTIVE_LEVEL:!BOARD_LED_ACTIVE_LEVEL)!=ESP_OK){vTaskDelete(NULL);}vTaskDelay(1);
    }
}
bool health_port_start(void)
{
    lock=xSemaphoreCreateMutex();if(lock==NULL){return false;}
    gpio_config_t led={.pin_bit_mask=1ULL<<APP_LED_GPIO,.mode=GPIO_MODE_OUTPUT};
    if(gpio_config(&led)!=ESP_OK){return false;}
    if(xTaskCreatePinnedToCore(acquire,"mpu",4096,NULL,5,NULL,1)!=pdPASS){return false;}
    return xTaskCreate(led_task,"health_led",2048,NULL,3,NULL)==pdPASS;
}
size_t health_port_vibration(int16_t *xyz,size_t capacity)
{
    if(xyz==NULL||capacity>VIB_N||lock==NULL||!atomic_load(&available)){return 0;}
    if(xSemaphoreTake(lock,0)!=pdTRUE){return 0;}size_t count=used<capacity?used:capacity;
    for(size_t i=0;i<count;++i){size_t index=(head+VIB_N-count+i)%VIB_N;for(size_t a=0;a<3;++a){xyz[i*3U+a]=ring[index][a];}}xSemaphoreGive(lock);return count;
}
bool health_diagnostic_led(void)
{
    if(!diagnostic_gate_take(&led_gate)){return false;}bool ok=true;
    for(unsigned i=0;i<6U;++i){if(gpio_set_level(APP_LED_GPIO,(i%2U)==0U?BOARD_LED_ACTIVE_LEVEL:!BOARD_LED_ACTIVE_LEVEL)!=ESP_OK){ok=false;}vTaskDelay(pdMS_TO_TICKS(120));}
    diagnostic_gate_release(&led_gate);return ok;
}
bool health_diagnostic_mpu(diagnostic_mpu_t *r,bool rate_test)
{
    if(r==NULL||!diagnostic_gate_take(&mpu_gate)){return false;}memset(r,0,sizeof(*r));mpu_io_t io=imu_platform_io();
    bool ok=atomic_load(&available);if(!ok){ok=imu_platform_recover()&&mpu_begin(&sensor,&io)&&mpu_start(&sensor);}
    uint8_t bytes[14]={0},count[2]={0};
    ok=ok&&io.read(0x3b,bytes,14)&&io.read(0x75,&r->id,1)&&io.read(0x6b,&r->power,1)&&io.read(0x72,count,2);
    if(ok){for(unsigned i=0;i<3U;++i){uint16_t bits=(uint16_t)(((uint16_t)bytes[i*2U]<<8)|bytes[i*2U+1U]);r->accel[i]=(int16_t)(bits<=32767U?(int32_t)bits:(int32_t)bits-65536);}
        uint16_t temp=(uint16_t)(((uint16_t)bytes[6]<<8)|bytes[7]);r->die=(float)(temp<=32767U?(int32_t)temp:(int32_t)temp-65536)/340.0F+36.53F;r->fifo=((unsigned)count[0]<<8)|count[1];
        if(xSemaphoreTake(lock,portMAX_DELAY)==pdTRUE){size_t last=(head+VIB_N-1U)%VIB_N;memcpy(r->last,ring[last],sizeof(r->last));r->total=lifetime;xSemaphoreGive(lock);}
    }
    if(ok&&rate_test){ok=mpu_start(&sensor);unsigned samples=0;uint64_t start=io.now_us();while(ok&&io.now_us()-start<500000ULL){uint8_t fill[2];ok=io.read(0x72,fill,2);unsigned remaining=ok?(((unsigned)fill[0]<<8)|fill[1])/6U*6U:0;uint8_t discard[30];while(ok&&remaining>0U){unsigned n=remaining>30U?30U:remaining;ok=io.read(0x74,discard,n);if(ok){samples+=n/6U;}remaining-=n;}vTaskDelay(1);}r->rate=(float)((double)samples*1000000/(double)(io.now_us()-start));}
    bool restored=mpu_start(&sensor);atomic_store(&available,ok&&restored);diagnostic_gate_release(&mpu_gate);return ok&&restored;
}
/* Bounded open-drain bitbang, including clock-stretch timeout. */
static int bb_sda,bb_scl;
static bool bb_ok;
static void bb_data(int value){if(gpio_set_level(bb_sda,(uint32_t)value)!=ESP_OK){bb_ok=false;}esp_rom_delay_us(10);}
static void bb_clock(int value){if(gpio_set_level(bb_scl,(uint32_t)value)!=ESP_OK){bb_ok=false;}if(value){int64_t start=esp_timer_get_time();while(!gpio_get_level(bb_scl)&&esp_timer_get_time()-start<1000){}if(!gpio_get_level(bb_scl)){bb_ok=false;}}esp_rom_delay_us(10);}
static void bb_start(void){bb_data(1);bb_clock(1);bb_data(0);bb_clock(0);}
static void bb_stop(void){bb_data(0);bb_clock(1);bb_data(1);}
static bool bb_write(uint8_t byte){for(unsigned i=0;i<8U;++i){bb_data((byte&0x80U)!=0U);bb_clock(1);bb_clock(0);byte=(uint8_t)(byte<<1);}bb_data(1);bb_clock(1);bool ack=gpio_get_level(bb_sda)==0;bb_clock(0);return ack&&bb_ok;}
static uint8_t bb_read(bool ack){uint8_t value=0;bb_data(1);for(unsigned i=0;i<8U;++i){bb_clock(1);value=(uint8_t)((value<<1)|(gpio_get_level(bb_sda)!=0));bb_clock(0);}bb_data(ack?0:1);bb_clock(1);bb_clock(0);bb_data(1);return value;}
static void diagnostic_print(const char *text){(void)imu_platform_send(text,strlen(text));}
bool health_diagnostic_i2c(bool bitbang)
{
    if(!diagnostic_gate_take(&mpu_gate)){return false;}bool ok=imu_platform_release_bus();char line[512];
    if(ok&&!bitbang){gpio_config_t pins={.pin_bit_mask=(1ULL<<APP_I2C_SDA_GPIO)|(1ULL<<APP_I2C_SCL_GPIO),.mode=GPIO_MODE_INPUT};ok=gpio_config(&pins)==ESP_OK;int sda=gpio_get_level(APP_I2C_SDA_GPIO),scl=gpio_get_level(APP_I2C_SCL_GPIO);ok=(gpio_pullup_en(APP_I2C_SDA_GPIO)==ESP_OK)&&ok;ok=(gpio_pullup_en(APP_I2C_SCL_GPIO)==ESP_OK)&&ok;vTaskDelay(1);(void)snprintf(line,sizeof(line),"# idle lines, no pull-up: SDA(IO%d)=%d SCL(IO%d)=%d | with ESP pull-up: SDA=%d SCL=%d (expect 1 1 / 1 1)\n",APP_I2C_SDA_GPIO,sda,APP_I2C_SCL_GPIO,scl,gpio_get_level(APP_I2C_SDA_GPIO),gpio_get_level(APP_I2C_SCL_GPIO));diagnostic_print(line);
        ok=imu_platform_recover()&&ok;unsigned found=0;size_t used_line=(size_t)snprintf(line,sizeof(line),"# I2C devices:");for(unsigned address=1;address<127U;++address){if(imu_platform_scan_address(address)){++found;if(used_line+6U<sizeof(line)){used_line+=(size_t)snprintf(line+used_line,sizeof(line)-used_line," 0x%02X",address);}}}if(used_line<sizeof(line)){(void)snprintf(line+used_line,sizeof(line)-used_line,"  (%u found; expect only 0x%02X)\n",found,MPU_ADDR);}diagnostic_print(line);
    }else if(ok){for(unsigned order=0;order<2U;++order){bb_sda=order?APP_I2C_SCL_GPIO:APP_I2C_SDA_GPIO;bb_scl=order?APP_I2C_SDA_GPIO:APP_I2C_SCL_GPIO;bb_ok=true;
            gpio_config_t pins={.pin_bit_mask=(1ULL<<bb_sda)|(1ULL<<bb_scl),.mode=GPIO_MODE_INPUT_OUTPUT_OD,.pull_up_en=GPIO_PULLUP_ENABLE};if(gpio_config(&pins)!=ESP_OK){ok=false;break;}bb_data(1);for(unsigned i=0;i<9U;++i){bb_clock(0);bb_clock(1);}bb_stop();
            bb_start();bool aw=bb_write((uint8_t)(MPU_ADDR<<1)),reg=bb_write(0x75);bb_start();bool ar=bb_write((uint8_t)((MPU_ADDR<<1)|1));uint8_t who=bb_read(false);bb_stop();bb_start();bool wake=bb_write((uint8_t)(MPU_ADDR<<1))&&bb_write(0x6b)&&bb_write(0);bb_stop();bb_start();bool accel_ok=bb_write((uint8_t)(MPU_ADDR<<1))&&bb_write(0x3b);bb_start();accel_ok=bb_write((uint8_t)((MPU_ADDR<<1)|1))&&accel_ok;int32_t accel[3]={0};for(unsigned i=0;i<3U;++i){uint16_t bits=(uint16_t)((uint16_t)bb_read(true)<<8);bits|=bb_read(i!=2U);accel[i]=bits<=32767U?(int32_t)bits:(int32_t)bits-65536;}bb_stop();if(!accel_ok){memset(accel,0,sizeof(accel));}
            (void)snprintf(line,sizeof(line),"# bit-bang SDA=IO%d SCL=IO%d: addr-W ack %d, reg ack %d, addr-R ack %d, WHO_AM_I 0x%02X, wake ack %d, accel %ld %ld %ld\n",bb_sda,bb_scl,aw,reg,ar,who,wake,(long)accel[0],(long)accel[1],(long)accel[2]);diagnostic_print(line);
            size_t pos=(size_t)snprintf(line,sizeof(line),"# bit-bang scan SDA=IO%d SCL=IO%d:",bb_sda,bb_scl);unsigned found=0;for(unsigned address=8;address<=0x77U;++address){bb_start();bool ack=bb_write((uint8_t)(address<<1));bb_stop();if(ack){++found;if(pos+6U<sizeof(line)){pos+=(size_t)snprintf(line+pos,sizeof(line)-pos," 0x%02X",address);}}}if(pos<sizeof(line)){(void)snprintf(line+pos,sizeof(line)-pos,found?"\n":" nothing answers\n");}diagnostic_print(line);ok=ok&&bb_ok;
        }(void)snprintf(line,sizeof(line),"# idle with pull-ups: IO%d=%d IO%d=%d\n",APP_I2C_SDA_GPIO,gpio_get_level(APP_I2C_SDA_GPIO),APP_I2C_SCL_GPIO,gpio_get_level(APP_I2C_SCL_GPIO));diagnostic_print(line);}
    mpu_io_t io=imu_platform_io();bool restored=imu_platform_recover()&&mpu_begin(&sensor,&io)&&mpu_start(&sensor);atomic_store(&available,restored);
    if(bitbang){(void)snprintf(line,sizeof(line),"# MPU init after bit-bang: %s\n",restored?"ok":"failed");diagnostic_print(line);}diagnostic_gate_release(&mpu_gate);return ok&&restored;
}
bool health_port_initial_done(void){return atomic_load(&initial_attempts_done);}
bool health_port_mpu(void){return atomic_load(&available);}
float health_port_die(void){float value=NAN;if(lock!=NULL&&xSemaphoreTake(lock,0)==pdTRUE){value=die_c;xSemaphoreGive(lock);}return value;}
void health_port_led(detector_state_t state,bool jam){atomic_store(&led_state,(unsigned)state|(jam?256U:0U));}
bool health_port_baseline(int operation,float *m,float *s)
{
    if(nvs_flash_init()!=ESP_OK){return false;}nvs_handle_t h;if(nvs_open("mh",NVS_READWRITE,&h)!=ESP_OK){return false;}
    esp_err_t error=ESP_OK;
    if(operation<0){uint32_t nf=0;size_t bytes=19U*sizeof(float);error=nvs_get_u32(h,"nf",&nf);if(error==ESP_OK&&nf==19){error=nvs_get_blob(h,"m",m,&bytes);if(bytes!=19U*sizeof(float)){error=ESP_FAIL;}bytes=19U*sizeof(float);if(error==ESP_OK){error=nvs_get_blob(h,"s",s,&bytes);}if(bytes!=19U*sizeof(float)){error=ESP_FAIL;}}else{error=ESP_FAIL;}}
    else if(operation==0){const char *keys[]={"nf","m","s"};for(size_t i=0;i<3;++i){esp_err_t e=nvs_erase_key(h,keys[i]);if(e!=ESP_OK&&e!=ESP_ERR_NVS_NOT_FOUND){error=e;}}}
    else{error=nvs_set_blob(h,"m",m,19U*sizeof(float));if(error==ESP_OK){error=nvs_set_blob(h,"s",s,19U*sizeof(float));}if(error==ESP_OK){error=nvs_set_u32(h,"nf",19);}}
    if(operation>=0&&error==ESP_OK){error=nvs_commit(h);}nvs_close(h);return error==ESP_OK;
}
