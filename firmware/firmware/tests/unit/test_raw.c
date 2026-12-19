/* Actual driver FIFO and encoder/decimator regression, PC executable. */
#include "raw_frame.h"
#include "mic_decimate.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint64_t now=1000000;
static unsigned fill=217,position,resets,reads;
static uint8_t interrupt_bits;
static bool read_reg(uint8_t reg,uint8_t *dst,size_t n)
{
    if(reg==0x72){assert(n==2);dst[0]=(uint8_t)(fill>>8);dst[1]=(uint8_t)fill;}
    else if(reg==0x3a){*dst=interrupt_bits;}
    else if(reg==0x74){assert(n%12U==0&&n<=24U);++reads;for(size_t i=0;i<n;i++){unsigned sample_byte=(position++)%12U;dst[i]=(uint8_t)(sample_byte%2U?sample_byte/2U+1U:0U);}}
    else{memset(dst,0,n);}return true;
}
static bool write_reg(uint8_t reg,uint8_t value){if(reg==0x6a&&value==0x44){++resets;position=0;}return true;}
static uint64_t time_us(void){return now;}
static void delay(uint32_t ms){now+=(uint64_t)ms*1000U;}
static void tick(void){now+=1000;}
int main(void)
{
    mpu_t s={.io={read_reg,write_reg,time_us,delay,tick},.running=true,.first=true,.next_us=1000000};mpu_block_t b;
    assert(mpu_read_block(&s,&b,0)==MPU_OK&&reads==9U);for(unsigned i=0;i<18;i++){for(unsigned a=0;a<6;a++){assert(b.axes[i][a]==(int16_t)(a+1U));}}
    uint8_t frame[230];memset(frame,0xcc,sizeof(frame));b.t0_us=0xfedcba98;b.axes[0][0]=-32768;
    assert(raw_frame_imu(frame,&b,65535,3)==228);assert(frame[0]==0xa5&&frame[1]==0x5a&&frame[2]==1&&frame[3]==3&&frame[4]==255&&frame[5]==255&&frame[6]==0x98&&frame[9]==0xfe&&frame[10]==18&&frame[11]==0&&frame[12]==0&&frame[13]==128&&frame[228]==0xcc);
    fill=1008;assert(mpu_read_block(&s,&b,0)==MPU_TIMEOUT&&resets==1U);fill=216;interrupt_bits=0x10;assert(mpu_read_block(&s,&b,0)==MPU_TIMEOUT&&resets==2U);interrupt_bits=0;s.next_us=now+1000;assert(mpu_read_block(&s,&b,0)==MPU_OK&&(b.flags&FLAG_GAP));assert(s.stats.sync_errors==1U);/* signed early read realigns, never unsigned wraps */
    mic_decimator_t dec={0};int16_t output=99;assert(!mic_decimate(&dec,256U<<8,&output)&&output==99);assert(mic_decimate(&dec,768U<<8,&output)&&output==2);assert(!mic_decimate(&dec,0x80000000U,&output));assert(mic_decimate(&dec,0x80000000U,&output)&&output==-32768);assert(!mic_decimate(&dec,0x7fffff00U,&output));assert(dec.pending);assert(mic_decimate(&dec,0x7fffff00U,&output)&&output==32767);
    puts("PASS228-byte frame,signed endian,sentinels,whole-record FIFO217/216,overflow count/IRQ,early signed sync,decimation odd carry/extrema");return 0;
}
