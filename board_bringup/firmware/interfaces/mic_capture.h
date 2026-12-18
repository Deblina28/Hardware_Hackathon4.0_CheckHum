/* Microphone packets cross a bounded single-producer/single-consumer queue. */
#ifndef MIC_CAPTURE_H
#define MIC_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
typedef struct { uint32_t t0_us; uint16_t seq; uint8_t flags; int16_t samples[MIC_PKT_SAMPLES]; } mic_packet_t;
/** @brief Initialize I2S and launch core0 capture once; false on resource/driver failure. */
bool mic_capture_start(void);
/** @brief Poll a complete packet without waiting.
 * @param[out] packet Borrowed non-null destination; unchanged when queue empty.
 * @return true if one packet copied, false otherwise.
 */
bool mic_capture_pop(mic_packet_t *packet);
/** @brief Read cumulative successfully queued packet count, modulo 2^32. */
uint32_t mic_capture_packets(void);
/** @brief Read cumulative queue-full drop count, modulo 2^32. */
uint32_t mic_capture_drops(void);
/** @brief Return whether nonzero decimated audio has arrived within the last16000 samples. */
bool mic_capture_live(void);
/** @brief True once a full16000 consecutive decimated zero samples were observed. */
bool mic_capture_zero_window(void);
#endif
