/* Portable Dallas scratchpad validation; no bus ownership. */
#ifndef DS18B20_H
#define DS18B20_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
/** @brief Compute reflected Dallas CRC-8, initial zero.
 * @param[in] bytes Borrowed readable input, non-null unless length zero.
 * @param[in] length Input bytes.
 * @return CRC; zero for null input.
 */
uint8_t ds18b20_crc(const uint8_t *bytes, size_t length);
/** @brief Validate nine-byte scratchpad CRC and reject 85C power-on value.
 * @param[in] bytes Borrowed nine-byte scratchpad; non-null.
 * @param[out] raw Signed sixteenths C; set INVALID on failure when non-null.
 * @return true on valid sample, false on null, CRC mismatch or 0x0550.
 */
bool ds18b20_decode(const uint8_t *bytes, int16_t *raw);
#endif
