/* Histogram robust baseline, EWMA slope drift and bounded alarm histories. */
#include "detector.h"
#include <math.h>
#include <string.h>
#include <float.h>
static unsigned bound(unsigned x,unsigned lo,unsigned hi){return x<lo?lo:(x>hi?hi:x);}
static double floor_scale(unsigned i,double m)
{
    switch(i){
    case 0:case 1:case 5:case 6:case 7:return 0.002;
    case 8:case 9:case 10:case 11:case 13:return 0.5;
    case 12:return 20;
    case 14:case 15:return 0.005;
    case 17:case 18:return 0.2;
    case 4:return 0.05;
    case 2:case 3:case 16:return 0.05*fabs(m);
    default:return 0;
    }
}
/* Insertion sort keeps all work bounded without libc qsort callbacks or allocation. */
static double median_values(double *v,unsigned n)
{
    for(unsigned i=1;i<n;++i){double value=v[i];unsigned j=i;while(j>0U&&v[j-1U]>value){v[j]=v[j-1U];--j;}v[j]=value;}
    return n%2U!=0U?v[n/2U]:(v[n/2U-1U]+v[n/2U])/2;
}
detector_config_t detector_defaults(void)
{
    detector_config_t c={.win_s=10,.learn_windows=60,.exact_windows=60,.hist_bins=512,.hist_span=12,
        .idle_cur_a=.03,.idle_vib_g=.015,.z_alert=6,.alert_n=3,.alert_m=4,.clear_n=6,.clear_z=4,
        .tau=30,.slope_every=6,.ring=36,.drift_e_hi=3,.drift_consec=3,.drift_e_lo=2,.drift_t=3,
        .drift_ttl_h=2,.health_win=6,.mode_hz=1.5,.mode_n=6,.min_ring=6,.z_clip_ewma=0,
        .temp_range_floor_c=1,.has_current=true};return c;
}
/* Reset only monitoring state; baseline storage is deliberately preserved. */
static void reset_monitor(detector_t *d)
{
    d->mode_ct=0;d->clear_ct=0;d->hit_pos=0;d->hit_count=0;d->health_pos=0;d->health_count=0;
    d->ring_pos=0;d->ring_count=0;d->post_phase=0;
    memset(d->hits,0,sizeof(d->hits));memset(d->consec,0,sizeof(d->consec));
    memset(d->history,0,sizeof(d->history));memset(d->health_history,0,sizeof(d->health_history));
    memset(&d->output,0,sizeof(d->output));d->output.top=-1;d->output.health=100;d->output.ttl_h=NAN;d->output.ttl_feat=-1;
    d->output.base=d->baseline?DETECTOR_OK:DETECTOR_LEARNING;d->output.state=d->output.base;
}
bool detector_begin(detector_t *d,const detector_config_t *config)
{
    if(d==NULL||config==NULL){return false;}detector_config_t c=*config;
    const double values[]={c.win_s,c.hist_span,c.idle_cur_a,c.idle_vib_g,c.z_alert,c.clear_z,c.tau,
        c.drift_e_hi,c.drift_e_lo,c.drift_t,c.drift_ttl_h,c.mode_hz,c.z_clip_ewma,c.temp_range_floor_c};
    for(size_t i=0;i<sizeof(values)/sizeof(values[0]);++i){if(!isfinite(values[i])||values[i]<0){return false;}}
    if(c.win_s<=0||c.hist_span<=0||c.tau<=0||c.learn_windows>UINT16_MAX){return false;}
    c.learn_windows=bound(c.learn_windows,1,UINT16_MAX);c.exact_windows=bound(c.exact_windows,1,360);
    c.hist_bins=bound(c.hist_bins,2,512);c.alert_m=bound(c.alert_m,1,8);c.alert_n=bound(c.alert_n,1,c.alert_m);
    c.clear_n=bound(c.clear_n,1,UINT32_MAX);c.ring=bound(c.ring,2,36);c.min_ring=bound(c.min_ring,2,c.ring);
    c.health_win=bound(c.health_win,1,16);c.slope_every=bound(c.slope_every,1,UINT32_MAX);
    c.drift_consec=bound(c.drift_consec,1,UINT32_MAX);c.mode_n=bound(c.mode_n,1,UINT32_MAX);
    if(!isfinite((double)c.slope_every*c.win_s)||!isfinite(c.hist_span*1e30)){return false;}
    memset(d,0,sizeof(*d));d->config=c;d->initialized=true;d->lam=-expm1(-1/c.tau);reset_monitor(d);return true;
}
/* Every accepted learning window is inserted exactly once, including init buffer. */
static void add_hist(detector_t *d,const float *x)
{
    unsigned bins=d->config.hist_bins;
    for(unsigned i=0;i<FEATURES_COUNT;++i){double position=floor(((double)x[i]-d->lo[i])/(d->hi[i]-d->lo[i])*bins);
        unsigned bin=position<=0?0:(position>=(double)bins?bins-1U:(unsigned)position);++d->hist[i][bin];}
}
static void init_hist(detector_t *d)
{
    for(unsigned i=0;i<FEATURES_COUNT;++i){
        for(unsigned j=0;j<d->buffered;++j){d->scratch[j]=d->exact[j][i];}
        double m=median_values(d->scratch,d->buffered);
        for(unsigned j=0;j<d->buffered;++j){d->scratch[j]=fabs((double)d->exact[j][i]-m);}
        double s=fmax(1.4826*median_values(d->scratch,d->buffered),floor_scale(i,m));
        if(i==17U||i==18U){s=fmax(s,d->config.temp_range_floor_c);}s=fmax(s,1e-12);
        d->lo[i]=m-d->config.hist_span*s;d->hi[i]=m+d->config.hist_span*s;
        /* Preserve a representable nonzero interval even for large constant medians. */
        if(!(d->hi[i]>d->lo[i])){d->lo[i]=nextafter(m,-INFINITY);d->hi[i]=nextafter(m,INFINITY);}
    }
    memset(d->hist,0,sizeof(d->hist));for(unsigned j=0;j<d->buffered;++j){add_hist(d,d->exact[j]);}d->hist_ready=true;
}
static double cdf(const detector_t *d,unsigned i,double x)
{
    unsigned bins=d->config.hist_bins;
    double p=(x-d->lo[i])/(d->hi[i]-d->lo[i])*bins;
    if(p<=0){return 0;}if(p>=bins){return 1;}
    unsigned bin=(unsigned)p;double total=0;
    for(unsigned b=0;b<bin;++b){total+=d->hist[i][b];}
    return (total+(p-bin)*d->hist[i][bin])/(double)d->n_learn;
}
static void finalise(detector_t *d)
{
    unsigned bins=d->config.hist_bins;
    for(unsigned i=0;i<FEATURES_COUNT;++i){
        double previous=0,cumulative=0,m=d->hi[i],width=(d->hi[i]-d->lo[i])/bins;
        for(unsigned b=1;b<=bins;++b){cumulative+=d->hist[i][b-1U];double next=cumulative/d->n_learn+(double)b*1e-12;
            if(next>=.5){m=d->lo[i]+((double)(b-1U)+(.5-previous)/(next-previous))*width;break;}previous=next;}
        double low=0,high=d->hi[i]-d->lo[i];
        for(unsigned j=0;j<50U;++j){double r=(low+high)/2;if(cdf(d,i,m+r)-cdf(d,i,m-r)>=.5){high=r;}else{low=r;}}
        d->median[i]=(float)m;d->scale[i]=(float)fmax(1.4826*high,floor_scale(i,m));
        if(d->scale[i]<=0){d->scale[i]=1e-12F;}
    }
    d->baseline=true;reset_monitor(d);
}
/* Oldest-first regression time is in hours; residual SE describes slope uncertainty. */
static void slope_tick(detector_t *d)
{
    detector_output_t *o=&d->output;const detector_config_t *c=&d->config;
    memcpy(d->history[d->ring_pos],o->e,sizeof(o->e));d->ring_pos=(d->ring_pos+1U)%c->ring;
    if(d->ring_count<c->ring){++d->ring_count;}unsigned n=d->ring_count;
    bool cond1=false,cond2=false;o->ttl_h=NAN;o->ttl_feat=-1;
    for(unsigned i=0;i<FEATURES_COUNT;++i){if(i==4U){continue;}
        if(fabs(o->e[i])>=c->drift_e_hi){if(d->consec[i]<UINT32_MAX){++d->consec[i];}}else{d->consec[i]=0;}
        if(d->consec[i]>=c->drift_consec){cond1=true;}
        if(n<c->min_ring){continue;}
        double dt=(double)c->slope_every*c->win_s/3600,mt=(double)(n-1U)*dt/2,my=0,sxx=0,sxy=0;
        unsigned start=(d->ring_pos+c->ring-n)%c->ring;
        for(unsigned k=0;k<n;++k){my+=d->history[(start+k)%c->ring][i];}my/=n;
        for(unsigned k=0;k<n;++k){double t=(double)k*dt-mt,y=d->history[(start+k)%c->ring][i];sxx+=t*t;sxy+=t*(y-my);}
        if(!(sxx>0)){continue;}double b=sxy/sxx,rss=0;
        for(unsigned k=0;k<n;++k){double residual=d->history[(start+k)%c->ring][i]-(my+b*((double)k*dt-mt));rss+=residual*residual;}
        double se=sqrt(rss/(double)(n>2U?n-2U:1U)/sxx)+1e-12,e=o->e[i];
        if(fabs(e)>=c->drift_e_lo&&((b>0&&e>0)||(b<0&&e<0))&&fabs(b/se)>=c->drift_t){
            double ttl=(6*(e>0?1:-1)-e)/b;if(!(ttl>0)){ttl=0;}
            if(ttl<=c->drift_ttl_h){cond2=true;}if(isnan(o->ttl_h)||ttl<o->ttl_h){o->ttl_h=ttl;o->ttl_feat=(int)i;}
        }
    }
    o->drift=cond1||cond2;
}
bool detector_update(detector_t *d,const float x[FEATURES_COUNT],detector_output_t *out)
{
    if(d==NULL||x==NULL||out==NULL||!d->initialized){return false;}
    for(unsigned i=0;i<FEATURES_COUNT;++i){if(!isfinite(x[i])){return false;}}
    if(d->baseline){for(unsigned i=0;i<FEATURES_COUNT;++i){double z=((double)x[i]-d->median[i])/d->scale[i];if(!isfinite(z)||fabs(z)>FLT_MAX){return false;}}}
    detector_output_t *o=&d->output;const detector_config_t *c=&d->config;
    if((!c->has_current||x[14]<c->idle_cur_a)&&x[0]<c->idle_vib_g){
        detector_output_t idle={0};
        idle.state=DETECTOR_IDLE;idle.idle=true;idle.health=100;idle.top=-1;
        idle.ttl_h=NAN;idle.ttl_feat=-1;
        idle.base=!d->baseline?DETECTOR_LEARNING:(o->alert?DETECTOR_ALERT:(o->drift?DETECTOR_DRIFT:DETECTOR_OK));
        *out=idle;return true;
    }
    o->slope_tick=false;o->idle=false;
    if(!d->baseline){
        ++d->n_learn;
        if(!d->hist_ready){memcpy(d->exact[d->buffered++],x,FEATURES_COUNT*sizeof(float));if(d->n_learn>=c->exact_windows){init_hist(d);}}
        else{add_hist(d,x);}
        if(d->n_learn>=c->learn_windows){if(!d->hist_ready){init_hist(d);}finalise(d);}
        *out=*o;out->state=DETECTOR_LEARNING;out->base=DETECTOR_LEARNING;out->top=-1;return true;
    }
    double azmax=0,largest[3]={0};
    for(unsigned i=0;i<FEATURES_COUNT;++i){o->z[i]=i==4U?0:(float)(((double)x[i]-d->median[i])/d->scale[i]);double a=fabs(o->z[i]);azmax=fmax(azmax,a);
        if(i!=4U){double square=a*a;for(unsigned j=0;j<3U;++j){if(square>largest[j]){for(unsigned k=2;k>j;--k){largest[k]=largest[k-1U];}largest[j]=square;break;}}}}
    if(fabs((double)x[4]-d->median[4])>c->mode_hz){if(d->mode_ct<UINT32_MAX){++d->mode_ct;}}else{d->mode_ct=0;}
    bool suspect=d->mode_ct>0;o->mode=d->mode_ct>=c->mode_n;
    bool hit=azmax>c->z_alert&&!suspect;
    d->hits[d->hit_pos]=hit;d->hit_pos=(d->hit_pos+1U)%c->alert_m;if(d->hit_count<c->alert_m){++d->hit_count;}
    unsigned hits=0;for(unsigned i=0;i<d->hit_count;++i){if(d->hits[i]){++hits;}}
    if(!o->alert&&hits>=c->alert_n){o->alert=true;d->clear_ct=0;}
    if(o->alert){if(azmax<c->clear_z){if(d->clear_ct<UINT32_MAX){++d->clear_ct;}}else{d->clear_ct=0;}
        if(d->clear_ct>=c->clear_n){o->alert=false;memset(d->hits,0,sizeof(d->hits));d->hit_count=0;d->hit_pos=0;}}
    if(!o->mode&&!suspect){for(unsigned i=0;i<FEATURES_COUNT;++i){double z=o->z[i];if(c->z_clip_ewma>0){z=fmax(-c->z_clip_ewma,fmin(c->z_clip_ewma,z));}o->e[i]=(float)(d->lam*z+(1-d->lam)*o->e[i]);}
        if(++d->post_phase>=c->slope_every){d->post_phase=0;slope_tick(d);o->slope_tick=true;}}
    else if(o->mode){o->drift=false;}
    double zr=sqrt((largest[0]+largest[1]+largest[2])/3);
    d->health_history[d->health_pos]=zr;d->health_pos=(d->health_pos+1U)%c->health_win;if(d->health_count<c->health_win){++d->health_count;}
    for(unsigned i=0;i<d->health_count;++i){d->scratch[i]=d->health_history[i];}double zm=median_values(d->scratch,d->health_count);
    o->health=(unsigned)lround(100/(1+(zm/4)*(zm/4)));
    o->base=o->alert?DETECTOR_ALERT:(o->drift?DETECTOR_DRIFT:DETECTOR_OK);o->state=o->base;o->top=0;
    for(unsigned i=1;i<FEATURES_COUNT;++i){if(i==4U){continue;}const float *values=o->base==DETECTOR_DRIFT?o->e:o->z;if(fabs(values[i])>fabs(values[o->top])){o->top=(int)i;}}
    *out=*o;return true;
}
bool detector_has_baseline(const detector_t *d){return d!=NULL&&d->initialized&&d->baseline;}
const float *detector_median(const detector_t *d){return detector_has_baseline(d)?d->median:NULL;}
const float *detector_scale(const detector_t *d){return detector_has_baseline(d)?d->scale:NULL;}
unsigned detector_learn_count(const detector_t *d){return d!=NULL&&d->initialized?d->n_learn:0;}
bool detector_learning(const detector_t *d){return d!=NULL&&d->initialized&&!d->baseline;}
bool detector_set_baseline(detector_t *d,const float m[FEATURES_COUNT],const float s[FEATURES_COUNT])
{
    if(d==NULL||!d->initialized||m==NULL||s==NULL){return false;}
    for(unsigned i=0;i<FEATURES_COUNT;++i){if(!isfinite(m[i])||!isfinite(s[i])||s[i]<=0){return false;}}
    memmove(d->median,m,sizeof(d->median));memmove(d->scale,s,sizeof(d->scale));d->baseline=true;d->n_learn=d->config.learn_windows;reset_monitor(d);return true;
}
const char *detector_state_name(detector_state_t state)
{
    switch(state){case DETECTOR_LEARNING:return "LEARNING";case DETECTOR_OK:return "OK";case DETECTOR_DRIFT:return "DRIFT";case DETECTOR_ALERT:return "ALERT";case DETECTOR_IDLE:return "IDLE";default:return "INVALID";}
}
const char *detector_hint(unsigned i)
{
    switch(i){case 0:case 5:return "imbalance";case 1:case 2:case 3:case 6:return "looseness";
    case 7:case 11:return "bearing/rub";case 14:case 15:case 16:return "load/electrical";
    case 17:case 18:return "overheating/airflow";case 8:case 9:case 10:case 12:case 13:return "airflow/blade";default:return "";}
}
