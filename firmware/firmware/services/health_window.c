/* No SDK or I/O; baseline persistence is caller supplied. */
#include "health_window.h"
#include <math.h>
#include <string.h>
bool health_window_begin(health_window_t *h,const detector_config_t *c)
{
    if(h==NULL||c==NULL){return false;}memset(h,0,sizeof(*h));
    if(!detector_begin(&h->detector,c)){return false;}
    h->output=h->detector.output;return true;
}
bool health_window_end(health_window_t *h,const int16_t *v,size_t n,const int32_t *mic,size_t m,const float *current,size_t k,float probe,float die,health_save_fn save,void *context)
{
    if(h==NULL){return false;}float *x=h->features;memset(x,0,19U*sizeof(float));features_config_t c=features_defaults();
    if(v!=NULL&&n>=2048U){if(!features_vibration(&c,v,2048U,x)){return false;}}
    bool alive=false;if(mic!=NULL){for(size_t i=0;i<m;++i){if(mic[i]!=0){alive=true;break;}}}
    if(alive&&m>=1024U){if(!features_sound(&c,mic,m,x[4],x)){return false;}}
    else{x[8]=-150;x[9]=-150;x[10]=-150;x[11]=-150;x[13]=-150;}
    if(!features_current(current,k,x)){return false;}
    x[17]=isfinite(probe)?probe:(isfinite(die)?die:25);x[18]=isfinite(die)?x[17]-die:0;
    bool before=detector_has_baseline(&h->detector);++h->windows;
    if(!detector_update(&h->detector,x,&h->output)){return false;}
    if(!before&&detector_has_baseline(&h->detector)&&save!=NULL){return save(h->detector.median,h->detector.scale,context);}return true;
}
bool health_window_live(health_window_t *h,bool available,bool off,float amps)
{
    if(h==NULL){return false;}double running=detector_has_baseline(&h->detector)?h->detector.median[14]:0;
    double limit=running>.03?1.8*running:.6;
    bool high=available&&!off&&fabs(amps)>limit,low=!available||off||fabs(amps)<.75*limit;
    h->high=high?h->high+1U:0;h->low=low?h->low+1U:0;
    if(h->high>=4U){h->jam=true;h->high=4;}if(h->low>=4U){h->jam=false;h->low=4;}return h->jam;
}
