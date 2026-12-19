/* FFT/Welch feature engine. No SDK, heap, I/O or application linkage. */
#include "features.h"
#include <math.h>
#include <float.h>
#include <string.h>
static const double pi=3.14159265358979323846;
static float re[FEATURES_FFT_MAX],im[FEATURES_FFT_MAX],window[FEATURES_FFT_MAX];
static float psd[FEATURES_FFT_MAX/2+1],acc[FEATURES_FFT_MAX/2+1];
static float axes[3][FEATURES_VIB_MAX];
const char *const features_names[FEATURES_COUNT]={
    "vib_rms_g","vib_peak_g","vib_crest","vib_kurt","rot_hz","vib_1x_g","vib_2x_g","vib_hf_g",
    "snd_rms_dbfs","snd_lo_db","snd_mid_db","snd_hi_db","snd_centroid_hz","snd_bpf_db",
    "cur_rms_a","cur_thd","cur_crest","temp_motor_c","temp_rise_c"
};
features_config_t features_defaults(void)
{
    const features_config_t config={1000,16000,1024,1024,8192,8388608,2,60,3};
    return config;
}
static bool valid_length(size_t n)
{
    return (n>=4U)&&(n<=FEATURES_FFT_MAX)&&((n&(n-1U))==0U);
}
static bool valid_config(const features_config_t *c)
{
    return (c!=NULL)&&valid_length(c->nper_vib)&&valid_length(c->nper_mic)&&
        isfinite(c->fs_vib)&&(c->fs_vib>0)&&isfinite(c->fs_mic)&&(c->fs_mic>0)&&
        isfinite(c->vib_lsb_per_g)&&(c->vib_lsb_per_g>=1e-6F)&&
        isfinite(c->mic_fs)&&(c->mic_fs>=1e-6F)&&isfinite(c->rot_lo_hz)&&
        isfinite(c->rot_hi_hz)&&(c->rot_lo_hz>=0)&&(c->rot_hi_hz>=c->rot_lo_hz);
}
/* Unscaled forward radix2 FFT with double twiddle recurrence and float workspace. */
static void fft(size_t n)
{
    for(size_t i=1,j=0;i<n;++i){
        size_t bit=n>>1;
        while((j&bit)!=0U){j^=bit;bit>>=1;}
        j^=bit;
        if(i<j){float v=re[i];re[i]=re[j];re[j]=v;v=im[i];im[i]=im[j];im[j]=v;}
    }
    for(size_t len=2;len<=n;len*=2U){
        double angle=-2*pi/(double)len,wr=cos(angle),wi=sin(angle);
        for(size_t offset=0;offset<n;offset+=len){
            double cr=1,ci=0;
            for(size_t j=0;j<len/2U;++j){
                size_t a=offset+j,b=a+len/2U;
                double tr=cr*re[b]-ci*im[b],ti=cr*im[b]+ci*re[b];
                re[b]=(float)(re[a]-tr);im[b]=(float)(im[a]-ti);
                re[a]=(float)(re[a]+tr);im[a]=(float)(im[a]+ti);
                double next=cr*wr-ci*wi;ci=cr*wi+ci*wr;cr=next;
            }
        }
    }
}
static double prepare(size_t n)
{
    double energy=0;
    memset(acc,0,sizeof(acc));
    for(size_t i=0;i<n;++i){window[i]=(float)(0.5-0.5*cos(2*pi*(double)i/(double)n));energy+=(double)window[i]*window[i];}
    return energy;
}
static void accumulate(size_t n)
{
    memset(im,0,n*sizeof(im[0]));fft(n);
    for(size_t i=0;i<=n/2U;++i){acc[i]+=(float)((double)re[i]*re[i]+(double)im[i]*im[i]);}
}
static void normalize(size_t n,size_t segments,double fs,double energy)
{
    for(size_t i=0;i<=n/2U;++i){psd[i]=(float)((double)acc[i]/((double)segments*fs*energy)*((i>0U&&i<n/2U)?2:1));}
}
static double overlap(double f,double df,double lo,double hi)
{
    return fmax(0,fmin(1,(fmin(hi,f+df/2)-fmax(lo,f-df/2))/df));
}
static double band(size_t nb,double df,double lo,double hi)
{
    double sum=0;
    for(size_t k=0;k<nb;++k){sum+=psd[k]*overlap((double)k*df,df,lo,hi);}
    return sum*df;
}
static float db10(double power){return (float)(10*log10(fmax(power,1e-30)));}
bool features_vibration(const features_config_t *c,const int16_t *xyz,size_t n,float out[FEATURES_COUNT])
{
    if(!valid_config(c)||(xyz==NULL)||(out==NULL)||(n<c->nper_vib)||(n>FEATURES_VIB_MAX)){return false;}
    double variance[3]={0},total=0,peak2=0;
    size_t best=0;
    for(size_t a=0;a<3U;++a){
        double mean=0;
        for(size_t i=0;i<n;++i){mean+=xyz[i*3U+a];}mean/=(double)n;
        for(size_t i=0;i<n;++i){double value=((double)xyz[i*3U+a]-mean)/c->vib_lsb_per_g;axes[a][i]=(float)value;variance[a]+=value*value;}
        variance[a]/=(double)n;total+=variance[a];if(variance[a]>variance[best]){best=a;}
    }
    double fourth=0;
    for(size_t i=0;i<n;++i){double mag=0;for(size_t a=0;a<3U;++a){mag+=(double)axes[a][i]*axes[a][i];}peak2=fmax(peak2,mag);double v=axes[best][i];fourth+=v*v*v*v;}
    fourth/=(double)n;
    size_t per=c->nper_vib,step=per/2U,segments=1U+(n-per)/step;
    double energy=prepare(per);
    for(size_t a=0;a<3U;++a){for(size_t s=0;s<segments;++s){for(size_t i=0;i<per;++i){re[i]=axes[a][s*step+i]*window[i];}accumulate(per);}}
    normalize(per,segments,c->fs_vib,energy);
    size_t nb=per/2U+1U,kbest=0;double df=(double)c->fs_vib/(double)per;
    for(size_t k=1;k+1U<nb;++k){double f=(double)k*df;if((f>=c->rot_lo_hz)&&(f<=c->rot_hi_hz)&&((kbest==0U)||(psd[k]>psd[kbest]))){kbest=k;}}
    double rotation=0;
    if(kbest!=0U){double y0=psd[kbest-1U],y1=psd[kbest],y2=psd[kbest+1U],den=y0-2*y1+y2;double d=den==0?0:0.5*(y0-y2)/den;rotation=((double)kbest+fmax(-0.5,fmin(0.5,d)))*df;}
    double rms=sqrt(total),peak=sqrt(peak2);
    out[0]=(float)rms;out[1]=(float)peak;out[2]=(float)(peak/fmax(rms,1e-12));out[3]=(float)(fourth/fmax(variance[best]*variance[best],1e-24));out[4]=(float)rotation;
    out[5]=(float)sqrt(band(nb,df,rotation-1.5,rotation+1.5));out[6]=(float)sqrt(band(nb,df,2*rotation-1.5,2*rotation+1.5));out[7]=(float)sqrt(band(nb,df,120,450));return true;
}
bool features_sound(const features_config_t *c,const int32_t *samples,size_t m,float rot,float out[FEATURES_COUNT])
{
    if(!valid_config(c)||(samples==NULL)||(out==NULL)||(m<c->nper_mic)||!isfinite(rot)||(rot<0)){return false;}
    double mean=0;
    for(size_t i=0;i<m;++i){if((samples[i]<-8388608)||(samples[i]>8388607)){return false;}mean+=(double)samples[i]/c->mic_fs;}mean/=(double)m;
    double squares=0;for(size_t i=0;i<m;++i){double value=(double)samples[i]/c->mic_fs-mean;squares+=value*value;}
    size_t per=c->nper_mic,segments=m/per;double energy=prepare(per);
    for(size_t s=0;s<segments;++s){for(size_t i=0;i<per;++i){re[i]=(float)(((double)samples[s*per+i]/c->mic_fs-mean)*window[i]);}accumulate(per);}
    normalize(per,segments,c->fs_mic,energy);
    double df=(double)c->fs_mic/(double)per,weighted=0,power=0;size_t nb=per/2U+1U;
    for(size_t k=0;k<nb;++k){double f=(double)k*df,p=psd[k]*overlap(f,df,50,8000);weighted+=f*p;power+=p;}
    double fb=(double)c->n_blades*rot;
    out[8]=(float)(20*log10(fmax(sqrt(squares/(double)m),1e-12)));out[9]=db10(band(nb,df,50,300));out[10]=db10(band(nb,df,300,2000));out[11]=db10(band(nb,df,2000,8000));out[12]=(float)(weighted/fmax(power,1e-30));out[13]=db10(band(nb,df,fb-2,fb+2));return true;
}
bool features_current(const float *samples,size_t k,float out[FEATURES_COUNT])
{
    if((out==NULL)||((samples==NULL)&&(k!=0U))){return false;}
    double sum=0,squares=0,peak=0;
    for(size_t i=0;i<k;++i){if(!isfinite(samples[i])){return false;}double v=samples[i];sum+=v;squares+=v*v;peak=fmax(peak,fabs(v));}
    if(k==0U){out[14]=0;out[15]=0;out[16]=0;return true;}
    double mean=sum/(double)k,power=squares/(double)k,rms=sqrt(power),variance=fmax(0,power-mean*mean);
    out[14]=(float)rms;out[15]=(float)(sqrt(variance)/fmax(rms,1e-9));out[16]=(float)(peak/fmax(rms,1e-9));return true;
}
