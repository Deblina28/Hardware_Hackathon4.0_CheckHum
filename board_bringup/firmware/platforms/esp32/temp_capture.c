/* Bit-banged single-probe 1-Wire owner; mailbox isolates conversion latency. */
#include "temp_capture.h"
#include "ds18b20.h"
#include "board.h"
#include "health_diagnostics.h"
#include "diagnostic_gate.h"
#include <stdio.h>
static diagnostic_gate_t diagnostic_gate;
#include <stdatomic.h>
static atomic_bool presence_seen;
#include "app_config.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
static QueueHandle_t mailbox;
static portMUX_TYPE slot_lock=portMUX_INITIALIZER_UNLOCKED;
/* Pin is validated during init; retain GPIO errors as bus faults. */
static bool level(uint32_t value) { return gpio_set_level(BOARD_OW_GPIO,value) == ESP_OK; }
/* Bound reset critical interval to 960us; release before leaving on any path. */
static bool reset_bus(void)
{
    portENTER_CRITICAL(&slot_lock);
    bool ok=level(0);
    esp_rom_delay_us(480);
    ok=level(1) && ok;
    esp_rom_delay_us(70);
    bool present=gpio_get_level(BOARD_OW_GPIO) == 0;
    esp_rom_delay_us(410);
    bool released=gpio_get_level(BOARD_OW_GPIO) != 0;
    portEXIT_CRITICAL(&slot_lock);
    if(ok && present && released){atomic_store(&presence_seen,true);}
    return ok && present && released;
}
static bool write_byte(uint8_t value)
{
    bool ok=true;
    for (unsigned bit=0; bit < 8U; ++bit) {
        bool one=(value&1U) != 0U;
        portENTER_CRITICAL(&slot_lock);
        bool low=level(0);
        esp_rom_delay_us(one ? 6U : 60U);
        bool high=level(1);
        esp_rom_delay_us(one ? 64U : 10U);
        portEXIT_CRITICAL(&slot_lock);
        ok=ok && low && high;
        value>>=1;
    }
    return ok;
}
static uint8_t read_byte(bool *ok)
{
    uint8_t value=0;
    for (unsigned bit=0; bit < 8U; ++bit) {
        portENTER_CRITICAL(&slot_lock);
        bool low=level(0);
        esp_rom_delay_us(3);
        bool high=level(1);
        esp_rom_delay_us(10);
        int sample=gpio_get_level(BOARD_OW_GPIO);
        esp_rom_delay_us(53);
        portEXIT_CRITICAL(&slot_lock);
        *ok=*ok && low && high;
        if (sample != 0) { value|=(uint8_t)(1U << bit); }
    }
    return value;
}
/* Long conversion wait is outside critical sections; never drives strong high. */
static void temperature_task(void *argument)
{
    (void)argument;atomic_store(&diagnostic_gate.started,true);
    bool configured=reset_bus() && write_byte(0xcc) && write_byte(0x4e) &&
                    write_byte(0x7f) && write_byte(0x7f) && write_byte(0x7f);
    uint32_t errors=0;
    TickType_t wake=xTaskGetTickCount();
    for (;;) {
        if(diagnostic_gate_poll(&diagnostic_gate)){wake=xTaskGetTickCount();}
        temp_reading_t reading={.t_us=(uint32_t)esp_timer_get_time(),.raw=TEMP_INVALID};
        bool ok=reset_bus() && write_byte(0xcc) && write_byte(0x44);
        vTaskDelay(pdMS_TO_TICKS(APP_TEMP_CONVERT_MS));
        ok=reset_bus() && ok;
        if (ok) { ok=write_byte(0xcc) && write_byte(0xbe); }
        uint8_t scratch[9]={0};
        if (ok) {
            for (size_t i=0; i < sizeof(scratch); ++i) { scratch[i]=read_byte(&ok); }
        }
        ok=ok && ds18b20_decode(scratch,&reading.raw);
        /* Startup configuration failure is observable once, then hot-plug can recover. */
        if (!configured) { ok=false; configured=true; }
        if (!ok) { reading.raw=TEMP_INVALID; reading.flags=FLAG_FAULT; ++errors; }
        reading.errors=errors;
        if (xQueueOverwrite(mailbox,&reading) != pdPASS) { ++errors; }
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(APP_TEMP_PERIOD_MS));
    }
}
bool temp_capture_start(void)
{
    if (mailbox != NULL) { return false; }
    if (!level(1)) { return false; }
    gpio_config_t config={.pin_bit_mask=1ULL << BOARD_OW_GPIO,
        .mode=GPIO_MODE_INPUT_OUTPUT_OD,.pull_up_en=GPIO_PULLUP_DISABLE,
        .pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
    if (gpio_config(&config) != ESP_OK) { return false; }
    mailbox=xQueueCreate(1U,sizeof(temp_reading_t));
    if (mailbox == NULL) { return false; }
    if (xTaskCreatePinnedToCore(temperature_task,"temperature",APP_TEMP_STACK_BYTES,NULL,2U,NULL,1) != pdPASS) {
        vQueueDelete(mailbox); mailbox=NULL; return false;
    }
    return true;
}
diagnostic_grade_t health_diagnostic_probe(char *detail,size_t capacity)
{
    if(detail==NULL||capacity==0U){return DIAG_FAIL;}
    if(!diagnostic_gate_take(&diagnostic_gate)){(void)snprintf(detail,capacity,"probe owner unavailable or pause timed out");return DIAG_FAIL;}
    diagnostic_grade_t grade=DIAG_FAIL;
    if(!reset_bus()){
        if(gpio_get_level(BOARD_OW_GPIO)!=0){(void)snprintf(detail,capacity,"no presence pulse on IO%d: check the probe wires",APP_OW_GPIO);}
        else{(void)snprintf(detail,capacity,"IO%d held low: check the 4.7k pull-up to 3V3 and the probe wires",APP_OW_GPIO);}
    }else{
        bool ok=write_byte(0xcc)&&write_byte(0x44);vTaskDelay(pdMS_TO_TICKS(800));
        ok=reset_bus()&&ok;if(ok){ok=write_byte(0xcc)&&write_byte(0xbe);}
        uint8_t bytes[9]={0};if(ok){for(size_t i=0;i<9U;++i){bytes[i]=read_byte(&ok);}}
        int16_t raw=TEMP_INVALID;ok=ok&&ds18b20_decode(bytes,&raw);
        if(ok){float c=(float)raw/16;grade=c< -20||c>100?DIAG_WARN:DIAG_PASS;
            (void)snprintf(detail,capacity,"%.2f C (12-bit, CRC ok) | hold the probe to see it rise",(double)c);
            temp_reading_t value={.t_us=(uint32_t)esp_timer_get_time(),.raw=raw};if(xQueueOverwrite(mailbox,&value)!=pdPASS){grade=DIAG_FAIL;}
        }else{(void)snprintf(detail,capacity,"no valid reading (CRC failed or line stuck): check the 4.7k pull-up and probe wires");}
    }
    diagnostic_gate_release(&diagnostic_gate);return grade;
}
bool temp_capture_present(void){return atomic_load(&presence_seen);}
bool temp_capture_pop(temp_reading_t *reading)
{
    return (mailbox != NULL) && (reading != NULL) && (xQueueReceive(mailbox,reading,0) == pdTRUE);
}
