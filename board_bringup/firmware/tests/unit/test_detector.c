/* Standalone PC detector regression runner; tests actual production implementation. */
#include "detector.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static detector_t learned,restored,saved;
static uint32_t random_state=12345;
static float noise(void)
{
    random_state=random_state*1664525U+1013904223U;
    return (float)(random_state>>8)/16777216.0F-0.5F;
}
static void equal_output(const detector_output_t *a,const detector_output_t *b)
{
    assert(a->state==b->state&&a->base==b->base&&a->health==b->health&&a->top==b->top);
    assert(a->ttl_feat==b->ttl_feat&&((isnan(a->ttl_h)&&isnan(b->ttl_h))||a->ttl_h==b->ttl_h));
    assert(a->mode==b->mode&&a->idle==b->idle&&a->slope_tick==b->slope_tick&&a->drift==b->drift&&a->alert==b->alert);
    for(unsigned i=0;i<FEATURES_COUNT;++i){assert(a->z[i]==b->z[i]&&a->e[i]==b->e[i]);}
}
int main(void)
{
    detector_config_t c=detector_defaults();detector_output_t o,p;float x[FEATURES_COUNT];
    assert(detector_begin(&learned,&c));
    for(unsigned j=0;j<60U;++j){for(unsigned i=0;i<FEATURES_COUNT;++i){x[i]=1.0F+noise()*0.001F;}x[4]=10+noise()*0.001F;
        assert(detector_update(&learned,x,&o)&&o.state==DETECTOR_LEARNING&&o.top==-1);}
    assert(detector_has_baseline(&learned)&&!detector_learning(&learned)&&detector_learn_count(&learned)==60U);
    assert(detector_begin(&restored,&c));assert(detector_set_baseline(&restored,learned.median,learned.scale));
    saved=learned;
    memcpy(x,learned.median,sizeof(x));assert(detector_update(&learned,x,&o)&&o.state==DETECTOR_OK&&o.health>90);
    assert(detector_update(&restored,x,&p));equal_output(&o,&p);
    for(unsigned j=0;j<4U;++j){x[0]=learned.median[0]+10*learned.scale[0];assert(detector_update(&learned,x,&o));assert(detector_update(&restored,x,&p));equal_output(&o,&p);if(j>=2U){assert(o.state==DETECTOR_ALERT&&o.top==0);}}
    assert(strcmp(detector_hint((unsigned)o.top),"imbalance")==0);
    saved=learned;x[0]=.01F;x[14]=.01F;
    assert(detector_update(&learned,x,&o)&&o.state==DETECTOR_IDLE&&o.base==DETECTOR_ALERT);
    assert(!o.alert&&!o.drift&&!o.mode&&!o.slope_tick&&o.top==-1&&o.health==100&&isnan(o.ttl_h)&&o.ttl_feat==-1);
    for(unsigned i=0;i<FEATURES_COUNT;++i){assert(o.z[i]==0&&o.e[i]==0);}
    assert(memcmp(&learned,&saved,sizeof(learned))==0);
    memcpy(x,learned.median,sizeof(x));for(unsigned j=0;j<6U;++j){assert(detector_update(&learned,x,&o));assert(detector_update(&restored,x,&p));equal_output(&o,&p);}assert(o.state==DETECTOR_OK);
    unsigned before=learned.n_learn;float e=learned.output.e[0];
    saved=learned;x[0]=.01F;x[14]=.01F;assert(detector_update(&learned,x,&o)&&o.state==DETECTOR_IDLE&&learned.n_learn==before&&learned.output.e[0]==e);
    assert(o.health==100U&&o.top==-1&&isnan(o.ttl_h)&&o.ttl_feat==-1);
    assert(!o.mode&&!o.slope_tick&&!o.drift&&!o.alert&&o.base==DETECTOR_OK);
    for(unsigned i=0;i<FEATURES_COUNT;++i){assert(o.z[i]==0&&o.e[i]==0);}
    assert(memcmp(&learned,&saved,sizeof(learned))==0);
    assert(detector_begin(&restored,&c));assert(detector_update(&restored,x,&p)&&p.state==DETECTOR_IDLE&&restored.n_learn==0U);
    assert(p.top==-1&&p.base==DETECTOR_LEARNING&&p.health==100&&isnan(p.ttl_h));
    assert(detector_begin(&learned,&c));
    assert(detector_set_baseline(&learned,saved.median,saved.scale));
    saved=learned;bool drift=false;
    for(unsigned j=0;j<240U;++j){memcpy(x,learned.median,sizeof(x));x[17]+=0.025F*(float)j*learned.scale[17];assert(detector_update(&learned,x,&o));if(o.state==DETECTOR_DRIFT&&isfinite(o.ttl_h)&&o.ttl_feat==17){drift=true;break;}}
    assert(drift);printf("PASS temperature drift TTL=%.6fh feature=%d\n",o.ttl_h,o.ttl_feat);
    learned=saved;memcpy(x,learned.median,sizeof(x));x[4]+=2;for(unsigned j=0;j<6U;++j){assert(detector_update(&learned,x,&o));assert(!o.slope_tick&&o.z[4]==0);}assert(o.mode);
    unsigned n=learned.n_learn;x[3]=NAN;assert(!detector_update(&learned,x,&o)&&learned.n_learn==n);
    c.exact_windows=999;c.hist_bins=999;c.ring=999;c.health_win=999;c.alert_m=999;
    assert(detector_begin(&restored,&c));assert(restored.config.exact_windows==360U&&restored.config.hist_bins==512U&&restored.config.ring==36U&&restored.config.health_win==16U&&restored.config.alert_m==8U);
    c=detector_defaults();c.learn_windows=2;assert(detector_begin(&restored,&c));for(unsigned i=0;i<FEATURES_COUNT;++i){x[i]=1;}assert(detector_update(&restored,x,&p));assert(detector_update(&restored,x,&p)&&p.state==DETECTOR_LEARNING&&restored.baseline);
    for(unsigned i=0;i<FEATURES_COUNT;++i){assert(isfinite(restored.median[i])&&restored.scale[i]>0);}
    printf("PASS learning/health,3-of4 alert,6-clear,idle freeze,baseline roundtrip,mode,invalid,bounds,early finalise; storage=%zu bytes\n",sizeof(detector_t));
    return 0;
}
