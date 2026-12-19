/* IEEE754 binary32 encoding independent of host endian/alignment. */
#include "health_packets.h"
#include <math.h>
#include <float.h>
#include <string.h>
_Static_assert(sizeof(float)==4&&FLT_RADIX==2&&FLT_MANT_DIG==24&&FLT_MAX_EXP==128,"binary32 required");
static void u16(uint8_t *p,uint16_t x){p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static void u32(uint8_t *p,uint32_t x){u16(p,(uint16_t)x);u16(p+2,(uint16_t)(x>>16));}
static void f32(uint8_t *p,float x){uint32_t bits;memcpy(&bits,&x,4);u32(p,bits);}
void health_pack_status(uint8_t *p,const detector_output_t *o,const float *f,uint8_t flags,uint16_t learned,uint16_t total,uint32_t win,float out_mv)
{
    if(p==NULL||o==NULL||f==NULL){return;}memset(p,0,HEALTH_STATUS_BYTES);
    p[0]=1;p[1]=(uint8_t)o->state;p[2]=(uint8_t)o->base;p[3]=(uint8_t)o->health;p[4]=o->top<0?255U:(uint8_t)o->top;p[5]=flags;p[7]=o->ttl_feat<0?255U:(uint8_t)o->ttl_feat;
    u16(p+8,learned);u16(p+10,total);u32(p+12,win);f32(p+16,(float)o->ttl_h);f32(p+20,out_mv);
    for(unsigned i=0;i<19U;++i){f32(p+24U+i*4U,f[i]);double z=(double)o->z[i]*100;int16_t encoded;
        if(isnan(z)){encoded=0;}else if(z>=32767){encoded=32767;}else if(z<=-32767){encoded=-32767;}else{encoded=(int16_t)lround(z);}u16(p+100U+i*2U,(uint16_t)encoded);}
}
void health_pack_live(uint8_t *p,uint8_t state,uint8_t flags,const float values[5])
{
    if(p==NULL||values==NULL){return;}p[0]=1;p[1]=state;p[2]=0;p[3]=flags;for(unsigned i=0;i<5U;++i){f32(p+4U+i*4U,values[i]);}
}
