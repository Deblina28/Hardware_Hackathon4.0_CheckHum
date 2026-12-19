/* Production window-service host checks; no hardware or SDK. */
#include "health_window.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static health_window_t h;
static int16_t vibration[2048*3];
static int32_t mic[8192];
static float amps[500];
static unsigned saves;
static bool save(const float *m,const float *s,void *context)
{
    (void)context;assert(isfinite(m[0])&&s[0]>0);++saves;return true;
}
int main(void)
{
    detector_config_t c=detector_defaults();assert(health_window_begin(&h,&c));
    for(unsigned i=0;i<2048U;++i){vibration[i*3U]=(int16_t)lround(4096*sin(2*3.141592653589793*10*i/1000));vibration[i*3U+2U]=8192;}
    for(unsigned i=0;i<500U;++i){amps[i]=.2F;}
    for(unsigned i=0;i<60U;++i){assert(health_window_end(&h,vibration,2048,mic,8192,amps,500,30,28,save,NULL));assert(h.output.state==DETECTOR_LEARNING);assert(h.features[8]==-150&&h.features[9]==-150&&h.features[13]==-150);}
    assert(saves==1&&h.detector.baseline);assert(health_window_end(&h,vibration,2048,mic,8192,amps,500,30,28,save,NULL));assert(h.output.state==DETECTOR_OK&&saves==1);
    for(unsigned i=0;i<3U;++i){assert(!health_window_live(&h,true,false,2));}assert(health_window_live(&h,true,false,2));
    for(unsigned i=0;i<3U;++i){assert(health_window_live(&h,true,true,0));}assert(!health_window_live(&h,true,true,0));
    puts("PASS60 learning windows,save callback once,silent mic fallback,JAM four-high/four-low");return 0;
}
