/* Exhaustive wire offset checks with independent host decoding. */
#include "health_packets.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned get16(const uint8_t *p){return (unsigned)p[0]|((unsigned)p[1]<<8);}
static float getfloat(const uint8_t *p){uint32_t bits=(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);float value;memcpy(&value,&bits,4);return value;}
int main(int argc,char **argv)
{
    uint8_t status[138],live[24];detector_output_t o={.state=DETECTOR_DRIFT,.base=DETECTOR_OK,.health=73,.top=-1,.ttl_feat=-1,.ttl_h=NAN};float f[19];
    for(unsigned i=0;i<19;++i){f[i]=(float)i+.25F;o.z[i]=(float)((int)i-9)*.25F;}
    o.z[0]=1000;o.z[1]=-1000;o.z[2]=NAN;o.z[3]=1.125F;
    health_pack_status(status,&o,f,0xa5,12,60,0x12345678,2463.5F);
    assert(status[0]==1&&status[1]==2&&status[2]==1&&status[3]==73&&status[4]==255&&status[5]==0xa5&&status[6]==0&&status[7]==255);
    assert(get16(status+8)==12&&get16(status+10)==60);assert(status[12]==0x78&&status[13]==0x56&&status[14]==0x34&&status[15]==0x12);
    assert(isnan(getfloat(status+16))&&getfloat(status+20)==2463.5F);
    for(unsigned i=0;i<19;++i){assert(getfloat(status+24+4*i)==f[i]);int expected=i==0?32767:i==1?-32767:i==2?0:i==3?113:(int)lround((double)o.z[i]*100);assert(get16(status+100+2*i)==(uint16_t)(int16_t)expected);}
    float values[5]={.125F,-.25F,2500,NAN,10.5F};health_pack_live(live,3,0x5a,values);
    assert(live[0]==1&&live[1]==3&&live[2]==0&&live[3]==0x5a);for(unsigned i=0;i<5;++i){assert(i==3?isnan(getfloat(live+4+4*i)):getfloat(live+4+4*i)==values[i]);}
    if(argc==3){FILE *file=fopen(argv[1],"wb");assert(file);assert(fwrite(status,1,sizeof(status),file)==sizeof(status));assert(fclose(file)==0);file=fopen(argv[2],"wb");assert(file);assert(fwrite(live,1,sizeof(live),file)==sizeof(live));assert(fclose(file)==0);}
    puts("PASS all STATUS/LIVE offsets,reserved,sentinels,NaN,z round/clamp");return 0;
}
