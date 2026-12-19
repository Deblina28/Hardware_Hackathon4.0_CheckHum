/* SDK-neutral latest-value BLE handoff. */
#ifndef HEALTH_BLE_H
#define HEALTH_BLE_H
#include <stdbool.h>
#include <stdint.h>
/** @brief Initialize optional BLE once; false on failure, app remains operational. */
bool health_ble_start(void);
/** @brief Return true only while peripheral is advertising. */
bool health_ble_advertising(void);
/** @brief Return permanent MAC-derived advertised name. */
const char *health_ble_name(void);
/** @brief Copy latest packet; no transport waits.
 * @param[in] status True for138-byte STATUS, false for24-byte LIVE.
 * @param[in] bytes Borrowed complete packet; copied synchronously, null ignored.
 */
void health_ble_publish(bool status,const uint8_t *bytes);
/** @brief Consume queued command without waiting; zero if none. */
uint8_t health_ble_command(void);
#endif
