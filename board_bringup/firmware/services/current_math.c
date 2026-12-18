/* Explicit reversed transfer and safe wire rounding. */
#include "current_math.h"
#include "app_config.h"
#include <math.h>
#include <stddef.h>
bool current_zero_valid(float zero_mv)
{
    return isfinite(zero_mv) && (zero_mv >= APP_CUR_ZERO_MIN_MV) && (zero_mv <= APP_CUR_ZERO_MAX_MV);
}
int16_t current_math_ma(float mean_mv, float spread_mv, float zero_mv, bool *off)
{
    if (off == NULL) { return 0; }
    *off=!isfinite(mean_mv) || !isfinite(spread_mv) || !current_zero_valid(zero_mv) ||
         (mean_mv < ACS_OFF_MV) || (spread_mv > ACS_FLOAT_MV) || (spread_mv < 0.0F);
    if (*off) { return 0; }
    double ma=((double)mean_mv-zero_mv)*1000.0/ACS_MV_PER_A;
    if (ACS_REVERSED != 0) { ma=-ma; }
    if (ma > INT16_MAX) { return INT16_MAX; }
    if (ma < INT16_MIN) { return INT16_MIN; }
    return (int16_t)lround(ma);
}
