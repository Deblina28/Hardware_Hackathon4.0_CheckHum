/* Reference output text; no hardware claims without caller-supplied measurements. */
#include "diagnostic_text.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
bool diagnostic_result(char *dst,size_t capacity,diagnostic_counts_t *counts,diagnostic_grade_t grade,const char *label,const char *detail)
{
    if(dst==NULL||counts==NULL||label==NULL||detail==NULL||grade>DIAG_FAIL){return false;}
    const char *name=grade==DIAG_PASS?"PASS":grade==DIAG_WARN?"WARN":"FAIL";
    int n=snprintf(dst,capacity,"#  [%-4s] %-22s %s\n",name,label,detail);
    if(n<0||(size_t)n>=capacity){return false;}
    if(grade==DIAG_PASS){++counts->pass;}else if(grade==DIAG_WARN){++counts->warn;}else{++counts->fail;}return true;
}
const char *diagnostic_adc_text(double off,double on,double noise,double threshold,double floating)
{
    if(!isfinite(off)||!isfinite(on)||!isfinite(noise)){return "ADC measurement failed";}
    if(on>threshold){return "ACS712 driving the pin";}
    if(fabs(off-on)>150||noise>floating){return "pin FLOATING: OUT wire open or ACS712 unpowered";}
    return "pin held near 0 V: ACS712 unpowered or OUT shorted to GND";
}
const char *diagnostic_sd_text(int up,int down)
{
    if(up==1&&down==0){return "nothing drives SD: SD wire not connected, or mic not clocked (check SCK col 13, WS col 15)";}
    if(up==0&&down==0){return "SD held LOW: mic probably has no power (check VCC to + rail, GND), or SD shorted to GND";}
    return "SD held HIGH: SD shorted to 3V3?";
}
bool diagnostic_footer(char *dst,size_t capacity,const diagnostic_counts_t *counts)
{
    if(dst==NULL||counts==NULL){return false;}char dash[88],equals[88];memset(dash,'-',87);dash[87]=0;memset(equals,'=',87);equals[87]=0;
    int n=snprintf(dst,capacity,"# %s\n# RESULT: %u PASS, %u WARN, %u FAIL %s\n# %s\n#\n",dash,counts->pass,counts->warn,counts->fail,counts->fail?"(see FAIL lines)":"-> ALL SENSORS WORKING",equals);
    return n>=0&&(size_t)n<capacity;
}
