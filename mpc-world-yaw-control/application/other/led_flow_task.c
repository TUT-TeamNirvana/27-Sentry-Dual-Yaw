/* C-board state LED. One periodic owner; no decorative color flow. */
#include <stdbool.h>

#include "led_flow_task.h"
#include "bsp_led.h"
#include "chassis_omni.h"
#include "cmsis_os.h"

volatile uint32_t status_led_color = 0xFFFF0000U;
#if (CHASSIS_TYPE == CHASSIS_OMNI_WHEEL)
static bool startup_complete;
#endif

void StatusLED_Update(void)
{
    uint32_t color = 0xFFFF0000U;
#if (CHASSIS_TYPE == CHASSIS_OMNI_WHEEL)
    ChassisStatus_t s;
    if (ChassisReadStatus(&s)) {
        if (!s.initialized) startup_complete=false;
        else if (!CHASSIS_YAW_RATE_ENABLE || s.imu_ready) startup_complete=true;
        /* IMU首次就绪之前红灯；初始化完成后的未使能/故障统一紫灯。 */
        if (startup_complete) {
            color=0xFF800080U;
            if (s.armed && s.remote_online && s.motors_online &&
                (!CHASSIS_YAW_RATE_ENABLE || s.imu_ready) && s.reason==CHASSIS_STOP_NONE) {
                if (s.mode==CHASSIS_NO_FOLLOW) color=0xFF0000FFU;
                else if (s.mode==CHASSIS_SPIN) color=0xFF00FF00U;
            }
        }
    }
#endif
    status_led_color = color;
    aRGB_led_show(color);
}

void led_RGB_flow_task(void const *argument)
{
    (void)argument;
    for (;;) { StatusLED_Update(); osDelay(20); }
}
