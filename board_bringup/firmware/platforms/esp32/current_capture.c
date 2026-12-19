/* Sole ADC/NVS owner; bounded queues keep capture independent of output. */
#include "current_capture.h"
#include "current_math.h"
#include "board.h"
#include <stdatomic.h>
#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t calibration;
static QueueHandle_t blocks,results,snapshots;
static atomic_bool zero_requested;
static float zero_mv=ACS_ZERO_MV;
/* Borrowed outputs updated only after a complete successful calibrated burst. */
static bool read_mv(unsigned count,float *mean,float *spread)
{
    if ((count == 0U) || (count > APP_CUR_ZERO_READS)) { return false; }
    uint32_t sum=0;
    int minimum=INT32_MAX,maximum=0;
    for (unsigned i=0;i<count;++i) {
        int raw,mv;
        if ((adc_oneshot_read(adc,ADC_CHANNEL_9,&raw) != ESP_OK) ||
            (adc_cali_raw_to_voltage(calibration,raw,&mv) != ESP_OK) || (mv < 0) || (mv > 5000)) { return false; }
        sum+=(uint32_t)mv;
        if (mv < minimum) { minimum=mv; }
        if (mv > maximum) { maximum=mv; }
    }
    *mean=(float)sum/(float)count; *spread=(float)(maximum-minimum);
    return true;
}
static bool save_zero(float value)
{
    nvs_handle_t handle;
    if (nvs_open("mh",NVS_READWRITE,&handle) != ESP_OK) { return false; }
    esp_err_t status=nvs_set_blob(handle,"acs0",&value,sizeof(value));
    if (status == ESP_OK) { status=nvs_commit(handle); }
    nvs_close(handle);
    return status == ESP_OK;
}
static void load_zero(void)
{
    nvs_handle_t handle;
    if (nvs_open("mh",NVS_READONLY,&handle) != ESP_OK) { return; }
    float value=0;
    size_t bytes=sizeof(value);
    esp_err_t status=nvs_get_blob(handle,"acs0",&value,&bytes);
    nvs_close(handle);
    if ((status == ESP_OK) && (bytes == sizeof(value)) && current_zero_valid(value)) { zero_mv=value; }
}
/* Skipped deadlines reset aggregation rather than manufacturing catch-up readings. */
static void current_task(void *argument)
{
    (void)argument;
    TickType_t wake=xTaskGetTickCount(),period=pdMS_TO_TICKS(CUR_PERIOD_MS);
    current_block_t block={0};
    unsigned count=0;
    uint32_t sum_mv=0;
    uint16_t sequence=0;
    bool gap=true;
    for (;;) {
        if (atomic_exchange(&zero_requested,false)) {
            float mean=NAN,spread=0;
            bool ok=read_mv(APP_CUR_ZERO_READS,&mean,&spread);
            current_zero_result_t result={.mv=mean,.accepted=ok && current_zero_valid(mean)};
            if (result.accepted) { result.saved=save_zero(mean); }
            if (result.saved) { zero_mv=mean; }
            if (xQueueOverwrite(results,&result) != pdPASS) { gap=true; }
            count=0;sum_mv=0;gap=true;wake=xTaskGetTickCount();
        }
        float mean=0,spread=0;
        bool valid=read_mv(ACS_AVG,&mean,&spread),off=true;
        int16_t ma=valid ? current_math_ma(mean,spread,zero_mv,&off) : 0;
        if (count == 0U) {
            block.t_us=(uint32_t)esp_timer_get_time();
            block.flags=gap ? FLAG_GAP : 0;gap=false;
        }
        if (!valid || off) { block.flags|=FLAG_FAULT; }
        block.amps[count]=off?0.0F:(float)(((double)mean-zero_mv)/ACS_MV_PER_A*(ACS_REVERSED?-1:1));
        block.ma[count]=ma;sum_mv+=(uint32_t)lroundf(mean);
        current_snapshot_t snapshot={.zero_mv=zero_mv,.out_mv=(uint16_t)lroundf(mean),.ma=ma,.off=off};
        if (xQueueOverwrite(snapshots,&snapshot) != pdPASS) { gap=true; }
        ++count;
        if (count == APP_CUR_SAMPLES) {
            block.out_mv=(uint16_t)((sum_mv+APP_CUR_SAMPLES/2U)/APP_CUR_SAMPLES);
            block.seq=sequence++;
            if (xQueueSend(blocks,&block,0) != pdTRUE) { gap=true; }
            count=0;sum_mv=0;
        }
        TickType_t now=xTaskGetTickCount();
        if ((TickType_t)(now-wake) >= period) { count=0;sum_mv=0;gap=true;wake=now; }
        vTaskDelayUntil(&wake,period);
    }
}
bool current_capture_start(void)
{
    if (blocks != NULL) { return false; }
    /* BLE may already have initialized NVS; initialization is idempotent, never erase. */
    if (nvs_flash_init() == ESP_OK) { load_zero(); }
    adc_unit_t unit;adc_channel_t mapped;
    if ((adc_oneshot_io_to_channel(BOARD_ISENSE_GPIO,&unit,&mapped) != ESP_OK) ||
        (unit != ADC_UNIT_1) || (mapped != BOARD_ISENSE_ADC_CHANNEL)) { return false; }
    adc_oneshot_unit_init_cfg_t config={.unit_id=ADC_UNIT_1};
    if (adc_oneshot_new_unit(&config,&adc) != ESP_OK) { return false; }
    adc_oneshot_chan_cfg_t channel={.atten=ADC_ATTEN_DB_12,.bitwidth=ADC_BITWIDTH_12};
    if (adc_oneshot_config_channel(adc,ADC_CHANNEL_9,&channel) != ESP_OK) { return false; }
    if (gpio_pullup_dis(BOARD_ISENSE_GPIO) != ESP_OK) { return false; }
    if (gpio_pulldown_en(BOARD_ISENSE_GPIO) != ESP_OK) { return false; }
    adc_cali_curve_fitting_config_t curve={.unit_id=ADC_UNIT_1,.chan=ADC_CHANNEL_9,
        .atten=ADC_ATTEN_DB_12,.bitwidth=ADC_BITWIDTH_12};
    if (adc_cali_create_scheme_curve_fitting(&curve,&calibration) != ESP_OK) { return false; }
    blocks=xQueueCreate(APP_CUR_QUEUE,sizeof(current_block_t));
    results=xQueueCreate(1U,sizeof(current_zero_result_t));
    snapshots=xQueueCreate(1U,sizeof(current_snapshot_t));
    if ((blocks == NULL) || (results == NULL) || (snapshots == NULL)) { return false; }
    current_snapshot_t initial={.zero_mv=zero_mv,.off=true};
    if (xQueueOverwrite(snapshots,&initial) != pdPASS) { return false; }
    return xTaskCreatePinnedToCore(current_task,"current",APP_CUR_STACK_BYTES,NULL,2U,NULL,1) == pdPASS;
}
bool current_capture_pop(current_block_t *block)
{
    return (blocks != NULL) && (block != NULL) && (xQueueReceive(blocks,block,0) == pdTRUE);
}
current_snapshot_t current_capture_snapshot(void)
{
    current_snapshot_t value={.zero_mv=ACS_ZERO_MV,.off=true};
    if (snapshots != NULL) {
        current_snapshot_t latest;
        if (xQueuePeek(snapshots,&latest,0) == pdTRUE) { value=latest; }
    }
    return value;
}
void current_capture_zero(void) { atomic_store(&zero_requested,true); }
bool current_capture_zero_result(current_zero_result_t *result)
{
    return (results != NULL) && (result != NULL) && (xQueueReceive(results,result,0) == pdTRUE);
}
