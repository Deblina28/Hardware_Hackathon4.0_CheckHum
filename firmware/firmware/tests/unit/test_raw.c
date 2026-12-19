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
static unsigned get16(const uint8_t *p){return (unsigned)p[0]|((unsigned)p[1]<<8);}
static uint32_t get32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static uint8_t stream[2048],pending[2048],expected[4][236];
static size_t stream_size,pending_size,found;
static const size_t lengths[4]={228,236,16,32};
/* Same magic search, limits and incomplete-buffer retention as recorder feed(). */
static void feed(const uint8_t *bytes,size_t length)
{
    assert(pending_size+length<=sizeof(pending));memcpy(pending+pending_size,bytes,length);pending_size+=length;size_t i=0;
    for(;;){size_t j=i;while(j+1U<pending_size&&(pending[j]!=0xa5||pending[j+1U]!=0x5a)){++j;}
        if(j+1U>=pending_size){if(pending_size>0U&&pending_size-1U>i){i=pending_size-1U;}break;}
        if(pending_size-j<12U){i=j;break;}unsigned type=pending[j+2U],n=get16(pending+j+10U);size_t payload;
        if(type==1&&n<=64U){payload=n*12U;}else if(type==2&&n<=512U){payload=n*2U;}else if(type==4&&n==2U){payload=4;}else if(type==6&&n==1U){payload=20;}else{i=j+1U;continue;}
        size_t end=j+12U+payload;if(pending_size<end){i=j;break;}assert(found<4U&&end-j==lengths[found]);assert(memcmp(pending+j,expected[found],lengths[found])==0);++found;i=end;
    }
    memmove(pending,pending+i,pending_size-i);pending_size-=i;
}
static void all_frames(void)
{
    mpu_block_t b={.t0_us=UINT32_MAX-7U};int16_t mic[MIC_PKT_SAMPLES];
    for(unsigned i=0;i<18U;++i){for(unsigned a=0;a<6U;++a){b.axes[i][a]=(int16_t)((int)i*100+(int)a-900);}}
    for(unsigned i=0;i<MIC_PKT_SAMPLES;++i){mic[i]=(int16_t)((int)i*300-16000);}mic[0]=INT16_MIN;mic[1]=INT16_MAX;mic[2]=(int16_t)0x5aa5;
    mpu_stats_t stats={.samples=0x12345678,.overflows=0x90abcdef,.sync_errors=0xfedcba98,.rate_x10=10001,.who_am_i=0x68};
    memset(expected,0xcc,sizeof(expected));
    assert(raw_frame_imu(expected[0],&b,65535,FLAG_GAP)==228);
    assert(raw_frame_mic(expected[1],mic,0,5,FLAG_GAP)==236);
    assert(raw_frame_temp(expected[2],TEMP_INVALID,-1234,1,7005,FLAG_FAULT)==16);
    assert(raw_frame_status(expected[3],&stats,0x10203040,2,14005,0)==32);
    const unsigned types[4]={1,2,4,6},counts[4]={18,112,2,1},sequences[4]={65535,0,1,2};const uint32_t times[4]={UINT32_MAX-7U,5,7005,14005};
    for(unsigned frame=0;frame<4U;++frame){const uint8_t *p=expected[frame];assert(p[0]==0xa5&&p[1]==0x5a&&p[2]==types[frame]);assert(p[3]==(frame<2U?FLAG_GAP:frame==2U?FLAG_FAULT:0));assert(get16(p+4)==sequences[frame]&&get32(p+6)==times[frame]&&get16(p+10)==counts[frame]);if(lengths[frame]<236U){assert(p[lengths[frame]]==0xcc);}}
    for(unsigned i=0;i<18U;++i){for(unsigned a=0;a<6U;++a){assert(get16(expected[0]+12U+i*12U+a*2U)==(uint16_t)b.axes[i][a]);}}
    for(unsigned i=0;i<MIC_PKT_SAMPLES;++i){assert(get16(expected[1]+12U+i*2U)==(uint16_t)mic[i]);}
    assert(get16(expected[2]+12)==0x8000&&get16(expected[2]+14)==(uint16_t)-1234);
    assert(get32(expected[3]+12)==stats.samples&&get32(expected[3]+16)==stats.overflows&&get32(expected[3]+20)==0x10203040&&get32(expected[3]+24)==stats.sync_errors&&get16(expected[3]+28)==10001&&expected[3][30]==0x68&&expected[3][31]==0);
    assert(raw_frame_mic(NULL,mic,0,0,0)==0&&raw_frame_mic(expected[1],NULL,0,0,0)==0&&raw_frame_temp(NULL,0,0,0,0,0)==0&&raw_frame_status(NULL,&stats,0,0,0,0)==0&&raw_frame_status(expected[3],NULL,0,0,0,0)==0);
    const char boot[]="ESP-ROM boot text\r\n";memcpy(stream,boot,sizeof(boot)-1U);stream_size=sizeof(boot)-1U;
    const uint8_t unknown[12]={0xa5,0x5a,99};memcpy(stream+stream_size,unknown,sizeof(unknown));stream_size+=sizeof(unknown);
    for(unsigned i=0;i<4U;++i){memcpy(stream+stream_size,expected[i],lengths[i]);stream_size+=lengths[i];}
    for(size_t chunk=1;chunk<=stream_size;chunk=chunk<32U?chunk+1U:chunk*2U){pending_size=0;found=0;for(size_t i=0;i<stream_size;){size_t n=stream_size-i;if(n>chunk){n=chunk;}feed(stream+i,n);i+=n;}assert(found==4U);}
}
int main(int argc,char **argv)
{
    all_frames();
    if(argc==2){FILE *file=fopen(argv[1],"wb");assert(file!=NULL);assert(fwrite(stream,1,stream_size,file)==stream_size);assert(fclose(file)==0);}
    mpu_t s={.io={read_reg,write_reg,time_us,delay,tick},.running=true,.first=true,.next_us=1000000};mpu_block_t b;
    assert(mpu_read_block(&s,&b,0)==MPU_OK&&reads==9U);for(unsigned i=0;i<18;i++){for(unsigned a=0;a<6;a++){assert(b.axes[i][a]==(int16_t)(a+1U));}}
    uint8_t frame[230];memset(frame,0xcc,sizeof(frame));b.t0_us=0xfedcba98;b.axes[0][0]=-32768;
    assert(raw_frame_imu(frame,&b,65535,3)==228);assert(frame[0]==0xa5&&frame[1]==0x5a&&frame[2]==1&&frame[3]==3&&frame[4]==255&&frame[5]==255&&frame[6]==0x98&&frame[9]==0xfe&&frame[10]==18&&frame[11]==0&&frame[12]==0&&frame[13]==128&&frame[228]==0xcc);
    fill=1008;assert(mpu_read_block(&s,&b,0)==MPU_TIMEOUT&&resets==1U);fill=216;interrupt_bits=0x10;assert(mpu_read_block(&s,&b,0)==MPU_TIMEOUT&&resets==2U);interrupt_bits=0;s.next_us=now+1000;assert(mpu_read_block(&s,&b,0)==MPU_OK&&(b.flags&FLAG_GAP));assert(s.stats.sync_errors==1U);/* signed early read realigns, never unsigned wraps */
    mic_decimator_t dec={0};int16_t output=99;assert(!mic_decimate(&dec,256U<<8,&output)&&output==99);assert(mic_decimate(&dec,768U<<8,&output)&&output==2);assert(!mic_decimate(&dec,0x80000000U,&output));assert(mic_decimate(&dec,0x80000000U,&output)&&output==-32768);assert(!mic_decimate(&dec,0x7fffff00U,&output));assert(dec.pending);assert(mic_decimate(&dec,0x7fffff00U,&output)&&output==32767);
    puts("PASS228-byte frame,signed endian,sentinels,whole-record FIFO217/216,overflow count/IRQ,early signed sync,decimation odd carry/extrema");return 0;
}
