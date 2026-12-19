/* ICS-43434 RX owner. No USB or BLE access from capture task. */
#include "mic_capture.h"
#include "board.h"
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
    (void)argument;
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
    const uint64_t start_us=(uint64_t)esp_timer_get_time();
    uint64_t frames=0;
    uint16_t sequence=0;
    bool gap=true;
    mic_decimator_t decimator={0};
    uint32_t zeros=0;
    mic_packet_t packet={0};
    size_t filled=0;
    for (;;) {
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
bool mic_capture_pop(mic_packet_t *packet)
{
    return (packets != NULL) && (packet != NULL) && (xQueueReceive(packets,packet,0) == pdTRUE);
}
uint32_t mic_capture_packets(void) { return atomic_load(&queued_count); }
bool mic_capture_zero_window(void) { return atomic_load(&zero_window); }
bool mic_capture_live(void) { return atomic_load(&live); }
uint32_t mic_capture_drops(void) { return atomic_load(&drop_count); }
