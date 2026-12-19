/* Portable explicit little-endian machine-health wire codec. */
#ifndef HEALTH_PACKETS_H
#define HEALTH_PACKETS_H
#include "detector.h"
#include <stdint.h>
enum { HEALTH_STATUS_BYTES=138, HEALTH_LIVE_BYTES=24 };
_Static_assert(24+19*4+19*2==HEALTH_STATUS_BYTES,"STATUS layout");
_Static_assert(4+5*4==HEALTH_LIVE_BYTES,"LIVE layout");
/** @brief Pack STATUS, borrowing all inputs only during call.
 * @param[out] dst Required138-byte destination.
 * @param[in] output Required detector result.
 * @param[in] features Required19 window features.
 * @param[in] flags Health bitfield.
 * @param[in] learned Learning count or completed total.
 * @param[in] total Configured learning windows.
 * @param[in] win Window number.
 * @param[in] out_mv ACS output millivolts.
 */
void health_pack_status(uint8_t *dst,const detector_output_t *output,const float *features,uint8_t flags,uint16_t learned,uint16_t total,uint32_t win,float out_mv);
/** @brief Pack LIVE into required24-byte destination; inputs borrowed.
 * @param[out] dst Destination.
 * @param[in] state Detector state.
 * @param[in] flags Health bits.
 * @param[in] values Five floats: vibration,current,OUT,probe,rotation.
 */
void health_pack_live(uint8_t *dst,uint8_t state,uint8_t flags,const float values[5]);
#endif
