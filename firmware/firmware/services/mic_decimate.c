/* Explicit sign extension and floor extraction avoid implementation-defined shifts. */
#include "mic_decimate.h"
#include <stddef.h>
bool mic_decimate(mic_decimator_t *state,uint32_t slot,int16_t *sample)
{
    if ((state == NULL) || (sample == NULL)) { return false; }
    uint32_t bits=slot >> 8;
    int32_t value=bits <= 0x7fffffU ? (int32_t)bits : (int32_t)bits-16777216;
    if (!state->pending) { state->first=value;state->pending=true;return false; }
    int64_t mean=((int64_t)state->first+value)/2;
    int64_t upper=mean >= 0 ? mean/256 : -((-mean+255)/256);
    *sample=(int16_t)upper;state->pending=false;return true;
}
