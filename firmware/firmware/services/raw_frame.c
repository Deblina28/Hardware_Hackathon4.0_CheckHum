/* Explicit little-endian fields, never native structures or padding. */
#include "raw_frame.h"
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put32(uint8_t *p,uint32_t v){put16(p,(uint16_t)v);put16(p+2,(uint16_t)(v>>16));}
static void header(uint8_t *p,uint8_t type,uint8_t flags,uint16_t seq,uint32_t time,uint16_t n)
{
    p[0]=0xa5;p[1]=0x5a;p[2]=type;p[3]=flags;put16(p+4,seq);put32(p+6,time);put16(p+10,n);
}
size_t raw_frame_imu(uint8_t *p,const mpu_block_t *b,uint16_t seq,uint8_t flags)
{
    if(p==NULL||b==NULL){return 0;}header(p,PKT_IMU,flags,seq,b->t0_us,IMU_PKT_SAMPLES);
    for(size_t i=0;i<IMU_PKT_SAMPLES;++i){for(size_t a=0;a<6U;++a){put16(p+12U+i*12U+a*2U,(uint16_t)b->axes[i][a]);}}return 228;
}
size_t raw_frame_mic(uint8_t *p,const int16_t *samples,uint16_t seq,uint32_t time,uint8_t flags)
{
    if(p==NULL||samples==NULL){return 0;}header(p,PKT_MIC,flags,seq,time,MIC_PKT_SAMPLES);
    for(size_t i=0;i<MIC_PKT_SAMPLES;++i){put16(p+12U+i*2U,(uint16_t)samples[i]);}return 236;
}
size_t raw_frame_temp(uint8_t *p,int16_t probe,int16_t die,uint16_t seq,uint32_t time,uint8_t flags)
{
    if(p==NULL){return 0;}header(p,PKT_TEMP,flags,seq,time,2);put16(p+12,(uint16_t)probe);put16(p+14,(uint16_t)die);return 16;
}
size_t raw_frame_status(uint8_t *p,const mpu_stats_t *s,uint32_t drops,uint16_t seq,uint32_t time,uint8_t flags)
{
    if(p==NULL||s==NULL){return 0;}header(p,PKT_STATUS,flags,seq,time,1);put32(p+12,s->samples);put32(p+16,s->overflows);put32(p+20,drops);put32(p+24,s->sync_errors);put16(p+28,s->rate_x10);p[30]=s->who_am_i;p[31]=0;return 32;
}
