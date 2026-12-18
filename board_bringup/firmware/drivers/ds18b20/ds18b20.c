/* Dallas CRC-8 and two's-complement temperature decoding. */
#include "ds18b20.h"
#include "app_config.h"
uint8_t ds18b20_crc(const uint8_t *bytes, size_t length)
{
    uint8_t crc=0;
    if (bytes == NULL) { return 0; }
    for (size_t i=0; i < length; ++i) {
        crc^=bytes[i];
        for (unsigned bit=0; bit < 8U; ++bit) {
            crc=(uint8_t)((crc >> 1) ^ ((crc&1U) != 0U ? 0x8cU : 0U));
        }
    }
    return crc;
}
bool ds18b20_decode(const uint8_t *bytes, int16_t *raw)
{
    if (raw == NULL) { return false; }
    *raw=TEMP_INVALID;
    if ((bytes == NULL) || (ds18b20_crc(bytes,8U) != bytes[8])) { return false; }
    uint16_t value=(uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
    if (value == 0x0550U) { return false; }
    *raw=(int16_t)(value <= INT16_MAX ? (int32_t)value : (int32_t)value-65536);
    return true;
}
