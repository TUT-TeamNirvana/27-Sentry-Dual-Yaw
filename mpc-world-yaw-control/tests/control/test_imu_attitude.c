#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "hardware.h"
#include "IMU.h"
static uint32_t now;
uint32_t HAL_GetTick(void){return now;}
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}
void __set_PRIMASK(uint32_t value){(void)value;}
int main(void)
{
    float q[4]={1,0,0,0}, w[3]={0.1f,0.2f,0.3f};
    IMUAttitude_t out;
    IMU_HeadingReset();
    for(now=1;now<=502;now++) {
        IMU_HeadingPublish(0,0.3f,true,now);
        IMU_AttitudePublish(q,w,true,now);
    }
    now=502; assert(IMU_ReadAttitude(&out));
    assert(out.sample_ms==now && out.q[0]==1 && out.gyro[2]==0.3f);
    now+=IMU_HEADING_MAX_AGE_MS;assert(!IMU_ReadAttitude(&out));
    now++;q[0]=NAN;IMU_AttitudePublish(q,w,true,now);
    assert(!IMU_ReadAttitude(&out));
    IMU_HeadingReset();assert(!IMU_ReadAttitude(&out));
    puts("PASS IMU attitude: coherent sample, warmup, stale, invalid and reset");
}
