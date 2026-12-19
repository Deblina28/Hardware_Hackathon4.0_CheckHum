/* MPU sole I2C owner, snapshot ring, baseline NVS and independent LED scheduling. */
#include "health_port.h"
#include "imu_platform.h"
#include "board.h"
#include "app_config.h"
#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "nvs.h"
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
    (void)arg;mpu_io_t io=imu_platform_io();uint64_t retry=0,die_time=0;unsigned attempts=0;bool previously_missing=false;
    for(;;){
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
            if(xSemaphoreTake(lock,portMAX_DELAY)==pdTRUE){for(size_t i=0;i<IMU_PKT_SAMPLES;++i){for(size_t a=0;a<3U;++a){ring[head][a]=block.axes[i][a];}head=(head+1U)%VIB_N;if(used<VIB_N){++used;}}xSemaphoreGive(lock);}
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
    (void)arg;for(;;){unsigned state=atomic_load(&led_state);uint64_t ms=(uint64_t)esp_timer_get_time()/1000U;bool on=false;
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
