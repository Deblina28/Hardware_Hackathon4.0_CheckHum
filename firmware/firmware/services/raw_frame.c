/* Never serializes native structures or alignment padding. */
#include "raw_frame.h"
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
size_t raw_frame_imu(uint8_t *p,const mpu_block_t *b,uint16_t seq,uint8_t flags)
{
    if(p==NULL||b==NULL){return 0;}p[0]=0xa5;p[1]=0x5a;p[2]=PKT_IMU;p[3]=flags;put16(p+4,seq);put16(p+6,(uint16_t)b->t0_us);put16(p+8,(uint16_t)(b->t0_us>>16));put16(p+10,IMU_PKT_SAMPLES);
    for(size_t i=0;i<IMU_PKT_SAMPLES;++i){for(size_t a=0;a<6U;++a){put16(p+12U+i*12U+a*2U,(uint16_t)b->axes[i][a]);}}return 228;
}
