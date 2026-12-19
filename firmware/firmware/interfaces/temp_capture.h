/* Latest-only temperature mailbox, single stream consumer. */
#ifndef TEMP_CAPTURE_H
#define TEMP_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct { uint32_t t_us, errors; int16_t raw; uint8_t flags; } temp_reading_t;
/** @brief Initialize open-drain bus and core1 priority2 task once; false on failure. */
bool temp_capture_start(void);
/** @brief Consume latest unread result with zero wait.
 * @param[out] reading Borrowed non-null destination, unchanged if empty.
 * @return true if consumed, false if empty/unavailable or null.
 */
bool temp_capture_pop(temp_reading_t *reading);
/** @brief True if a valid presence pulse and subsequent bus release have been observed. */
bool temp_capture_present(void);
#endif
