/* Synchronous app-requested hardware selftest; each owner grants exclusive access. */
#include "health_diagnostics.h"
#include "health_ble.h"
#include "health_port.h"
#include "imu_platform.h"
#include "app_config.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_clk_tree.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static void output(const char *text){(void)imu_platform_send(text,strlen(text));}
static void result(diagnostic_counts_t *counts,diagnostic_grade_t grade,const char *label,const char *detail)
{
    char line[640];if(diagnostic_result(line,sizeof(line),counts,grade,label,detail)){output(line);}vTaskDelay(pdMS_TO_TICKS(150));
}
void health_diagnostic_test(bool learning,unsigned count,unsigned total)
{
    diagnostic_counts_t counts={0};char detail[512],label[64];
    output("#\n# ==================== SELF-TEST : machine_health (Team 53 THUPID) ====================\n");
    esp_chip_info_t chip;esp_chip_info(&chip);uint32_t flash=0,hz=0;
    bool info=esp_flash_get_size(NULL,&flash)==ESP_OK&&esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU,ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,&hz)==ESP_OK;
    (void)snprintf(detail,sizeof(detail),"ESP32-S3 rev %u, %u cores @ %lu MHz, flash %lu MB, free heap %lu KB",chip.revision,chip.cores,(unsigned long)(hz/1000000U),(unsigned long)(flash/(1024U*1024U)),(unsigned long)(esp_get_free_heap_size()/1024U));
    result(&counts,info?DIAG_PASS:DIAG_FAIL,"MCU  Glyph ESP32-S3",info?detail:"chip/flash/clock query failed");
    bool led=health_diagnostic_led();(void)snprintf(label,sizeof(label),"LED  on-board (IO%d)",APP_LED_GPIO);result(&counts,led?DIAG_PASS:DIAG_FAIL,label,led?"blinked 3 times: check by eye":"LED owner unavailable or GPIO write failed");
    diagnostic_mpu_t mpu={0};bool vib=health_diagnostic_mpu(&mpu,true);double x=(double)mpu.accel[0]/8192,y=(double)mpu.accel[1]/8192,z=(double)mpu.accel[2]/8192,g=sqrt(x*x+y*y+z*z);
    if(!vib){(void)snprintf(detail,sizeof(detail),"no answer at 0x%02X on SDA IO%d / SCL IO%d: check GY-521 power and wires",MPU_ADDR,APP_I2C_SDA_GPIO,APP_I2C_SCL_GPIO);}
    else{(void)snprintf(detail,sizeof(detail),"id 0x%02X | gravity %.2f g (x %.2f y %.2f z %.2f) | %.0f samples/s | chip %.1f C",mpu.id,g,x,y,z,(double)mpu.rate,(double)mpu.die);}
    bool vib_pass=vib&&g>.8&&g<1.2&&mpu.rate>800&&mpu.rate<1200;result(&counts,vib_pass?DIAG_PASS:DIAG_FAIL,"VIB  MPU-6050 (I2C)",detail);
    if(vib_pass){static int16_t samples[500*3];size_t n=health_port_vibration(samples,500);double sums[3]={0},squares[3]={0},variance=0;for(size_t i=0;i<n;++i){for(unsigned a=0;a<3U;++a){double value=samples[i*3U+a];sums[a]+=value;squares[a]+=value*value;}}if(n>0U){for(unsigned a=0;a<3U;++a){variance+=fmax(0,squares[a]/(double)n-pow(sums[a]/(double)n,2));}}(void)snprintf(detail,sizeof(detail),"%.4f g rms over the last 0.5 s (tap the table and run 'test' again)",sqrt(variance)/8192);result(&counts,n==500U?DIAG_PASS:DIAG_FAIL,"VIB  live vibration",n==500U?detail:"insufficient recent samples to establish vibration RMS");}
    diagnostic_grade_t mic=health_diagnostic_mic(0,detail,sizeof(detail));result(&counts,mic,"SND  ICS-43434 (I2S)",detail);
    diagnostic_grade_t temp=health_diagnostic_probe(detail,sizeof(detail));result(&counts,temp,"TEMP DS18B20 (1-Wire)",detail);
    diagnostic_adc_t adc;bool adc_ok=health_diagnostic_adc(&adc,false);diagnostic_grade_t adc_grade=DIAG_FAIL;
    if(!adc_ok){(void)snprintf(detail,sizeof(detail),"ADC unavailable, owner timeout or calibrated read failed");}
    else if(adc.mv<ACS_OFF_MV||adc.spread>ACS_FLOAT_MV){adc_grade=DIAG_WARN;(void)snprintf(detail,sizeof(detail),"rig supply off: OUT %.0f mV on IO%d (sensor is powered by the 5 V rig; plug in the charger)",(double)adc.mv,APP_ISENSE_GPIO);}
    else{adc_grade=DIAG_PASS;double amps=((double)adc.mv-adc.zero)/ACS_MV_PER_A*(ACS_REVERSED?-1:1);(void)snprintf(detail,sizeof(detail),"OUT %.0f mV (zero %.0f mV, noise %lu mV) -> motor current %.3f A",(double)adc.mv,(double)adc.zero,(unsigned long)lroundf(adc.spread),amps);}result(&counts,adc_grade,"CUR  ACS712-05B (ADC)",detail);
    bool ble=health_ble_advertising();(void)snprintf(detail,sizeof(detail),"advertising as %s (open the dashboard to connect)",health_ble_name());result(&counts,ble?DIAG_PASS:DIAG_FAIL,"BLE  radio",ble?detail:"not advertising");
    if(learning){(void)snprintf(detail,sizeof(detail),"LEARNING: %u of %u windows (10 s each) of healthy running",count,total);}else{(void)snprintf(detail,sizeof(detail),"baseline ready (%u windows learned): monitoring for OK / DRIFT / ALERT",count);}result(&counts,(total>0U&&count<=total&&(learning||count==total))?DIAG_PASS:DIAG_FAIL,"AI   baseline detector",detail);
    if(diagnostic_footer(detail,sizeof(detail),&counts)){output(detail);}
}
