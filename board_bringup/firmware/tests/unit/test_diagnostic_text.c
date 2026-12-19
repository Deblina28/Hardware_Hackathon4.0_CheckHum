/* PC checks for exact diagnostic formatting, counting and decision boundaries. */
#include "diagnostic_text.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
int main(void)
{
    char line[512];diagnostic_counts_t c={0};
    assert(diagnostic_result(line,sizeof(line),&c,DIAG_PASS,"LED","blinked"));
    assert(strcmp(line,"#  [PASS] LED                    blinked\n")==0);
    assert(diagnostic_result(line,sizeof(line),&c,DIAG_WARN,"ADC","off"));
    assert(diagnostic_result(line,sizeof(line),&c,DIAG_FAIL,"MIC","zeros"));
    assert(c.pass==1&&c.warn==1&&c.fail==1);
    assert(!diagnostic_result(line,2,&c,DIAG_PASS,"x","y")&&c.pass==1);
    assert(diagnostic_footer(line,sizeof(line),&c));assert(strstr(line,"# RESULT: 1 PASS, 1 WARN, 1 FAIL (see FAIL lines)"));
    assert(line[0]=='#'&&line[1]==' ');for(unsigned i=2;i<89U;++i){assert(line[i]=='-');}assert(line[89]=='\n');
    assert(strcmp(diagnostic_adc_text(2500,1001,900,1000,400),"ACS712 driving the pin")==0);
    assert(strstr(diagnostic_adc_text(1151,1000,0,1000,400),"FLOATING"));
    assert(strstr(diagnostic_adc_text(0,0,401,1000,400),"FLOATING"));
    assert(strstr(diagnostic_adc_text(1150,1000,400,1000,400),"held near 0"));
    assert(strstr(diagnostic_sd_text(1,0),"nothing drives"));assert(strstr(diagnostic_sd_text(0,0),"held LOW"));assert(strstr(diagnostic_sd_text(1,1),"held HIGH"));assert(strstr(diagnostic_sd_text(0,1),"held HIGH"));
    c.fail=0;assert(diagnostic_footer(line,sizeof(line),&c)&&strstr(line,"ALL SENSORS WORKING"));
    puts("PASS result format/count/truncation/footer87/ADC strict decisions/SD truth table");return 0;
}
