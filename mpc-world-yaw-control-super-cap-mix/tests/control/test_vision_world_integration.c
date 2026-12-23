#include <assert.h>
#include <math.h>
#include <stdio.h>
#define PC_LINK_ENABLE 1
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "world_yaw.h"
#include "world_pitch.h"
#include <string.h>
#define DOUBLE_YAW_WORLD_CONFIG {.calibrated=true,.angle_kp=5,.speed_kp=100,.speed_ki=10, \
    .integral_max=100,.voltage_max=1000,.world_rate_max=4,.world_accel_max=10, \
    .brake_accel=10,.joint_limit=1.22173048f,.joint_margin=0.08726646f,.j_yaw=20,.yaw_k=0}
#include "../../application/gimbal/double_yaw_control.c"
#include "../../application/gimbal/world_yaw.c"
#include "../../components/controller/pid.c"

uint32_t DWT_GetCycleCount(void){return 0;}
float DWT_GetDeltaT(uint32_t *value){(void)value;return 0.01f;}
float LingzuPitchJointPosition(void){return 0.1f;}
uint32_t HAL_GetTick(void){return double_yaw.now;}
bool WorldPitchConfigValid(const WorldPitchConfig *c)
{ return c && c->calibrated && c->angle_kp > 0 && c->joint_margin > 0; }
void WorldPitchReset(WorldPitchState *s){ if(s) memset(s,0,sizeof(*s)); }
void WorldPitchStep(WorldPitchState *s, const WorldPitchConfig *c,
                    const WorldPitchInput *in, WorldPitchOutput *o)
{
    (void)c;
    if (!o) return;
    memset(o, 0, sizeof(*o));
    if (!s || !in || !in->feedback_valid) return;
    o->valid = true;
    o->tracking = in->command_valid;
    o->angle_reference = in->angle;
    o->rate_reference = in->rate;
    o->accel_reference = in->accel;
    o->imu_error = in->angle - in->imu_pitch;
    o->rate_cmd = in->rate + 4.0f * o->imu_error;
}
int main(void)
{
    double_yaw.rc_online=true;
    double_yaw.rc.rc.s[RC_SW_LEFT]=RC_SW_MID;
    double_yaw.rc.mouse.press_r=1;
    double_yaw.feedback.seen=true;
    double_yaw.feedback.relative_angle=0.5f;
    double_yaw.pc.online=double_yaw.pc.command_valid=true;
    double_yaw.pc.command.mode=SP_VISION_SEARCH;
    double_yaw.pc.command.big_yaw_yaw=0.4f;
    double_yaw.pc.command.big_yaw_pitch=0.2f;
    double_yaw.imu_yaw_angle=0.3f;
    /* world_pose 无效：退回相对角锁存。 */
    assert(ApplyVisionCommand());
    assert(fabsf(double_yaw.big_target-0.9f)<1e-6f);
    assert(!double_yaw.search_world_goal_valid);
    assert(fabsf(double_yaw.small_target-double_yaw.imu_yaw_angle)<1e-6f);
    assert(double_yaw.speed_feedforward==0 && !double_yaw.world_selected);
    double_yaw.feedback.relative_angle=0.7f;
    assert(ApplyVisionCommand());
    assert(fabsf(double_yaw.big_target-0.9f)<1e-6f); /* duplicate is not accumulated */
    double_yaw.pc.command.big_yaw_yaw=0.2f;
    assert(ApplyVisionCommand());assert(fabsf(double_yaw.big_target-0.9f)<1e-6f);
    /* world_pose 有效：锁存世界目标（仍由 relative + cmd 得到首拍 big_target）。 */
    double_yaw.world_pose_valid=true;
    double_yaw.world_pose=(WorldYawPose){.joint_jacobian=1,.yaw=0.2f,.yaw_rate=1,.platform_yaw=0.1f};
    double_yaw.feedback.relative_angle=0.5f;
    double_yaw.pc.command.big_yaw_yaw=0.35f;
    assert(ApplyVisionCommand());
    assert(double_yaw.search_world_goal_valid);
    assert(fabsf(double_yaw.search_world_goal-0.45f)<1e-6f);
    assert(fabsf(double_yaw.big_target-0.85f)<1e-6f);
    double_yaw.pc.command.mode=SP_VISION_AIM_FIRE;
    double_yaw.pc.command.yaw=0.2f;
    double_yaw.pc.command.yaw_vel=1;
    double_yaw.pc.command.yaw_acc=2;
    double_yaw.motor_speed=1;double_yaw.dt=0.01f;double_yaw.active=true;
    for(unsigned i=0;i<3;i++) {
        double_yaw.pc.command_count=i+1;
        double_yaw.now=double_yaw.pc.command_received_ms=100+i*10;
        double_yaw.feedback.received_ms=double_yaw.now;
        assert(ApplyVisionCommand());
    }
    assert(double_yaw.world_selected && double_yaw.world_output.tracking);
    assert(!double_yaw.search_latched && !double_yaw.search_world_goal_valid);
    assert(fabsf(double_yaw.world_output.inertia_ff) >= 40.0f - 1e-3f);
    /* 斜率限制：每拍最多 12000·dt，需逐拍收敛到世界电压（1cc1912 有意设计）。 */
    {
        const float step_max = 12000.0f * double_yaw.dt + 1e-3f;
        float prev = double_yaw.output;
        for (unsigned k = 0; k < 16U; ++k) {
            GimbalConsole();
            assert(fabsf(double_yaw.output-prev)<=step_max);
            prev = double_yaw.output;
            if (fabsf(double_yaw.output-double_yaw.world_output.voltage)<1e-3f) break;
        }
        assert(fabsf(double_yaw.output-double_yaw.world_output.voltage)<1e-3f);
    }
    double_yaw.now+=30;
    double_yaw.feedback.received_ms=double_yaw.now;
    assert(ApplyVisionCommand());assert(double_yaw.world_output.holding);
    assert(!double_yaw.world_output.fire_allowed);
    double_yaw.world_pose_valid=false;
    /* 失效后同样受斜率限制，逐拍衰减到 0。 */
    assert(ApplyVisionCommand());
    {
        const float step_max = 12000.0f * double_yaw.dt + 1e-3f;
        float prev = double_yaw.output;
        for (unsigned k = 0; k < 16U; ++k) {
            GimbalConsole();
            assert(fabsf(double_yaw.output-prev)<=step_max);
            prev = double_yaw.output;
            if (fabsf(double_yaw.output)<1e-3f) break;
        }
        assert(fabsf(double_yaw.output)<1e-3f);
    }
    double_yaw.encoder_angle=0.25f;
    double_yaw.pc.command.mode=SP_VISION_SEARCH;
    assert(ApplyVisionCommand());assert(!double_yaw.world_selected);
    /* Mode3：小 yaw 对齐大 yaw 正前方（enc→0）。 */
    assert(fabsf(double_yaw.small_target-(double_yaw.imu_yaw_angle-0.25f))<1e-6f);

    /* 左下：仍授权跟随；AIM_FIRE 也不得开火。左上：取消授权。 */
    double_yaw.rc.rc.s[RC_SW_LEFT]=RC_SW_DOWN;
    double_yaw.world_pose_valid=true;
    double_yaw.pc.command.mode=SP_VISION_AIM_FIRE;
    double_yaw.pc.command_count++;
    double_yaw.now=double_yaw.pc.command_received_ms=double_yaw.feedback.received_ms=2000;
    assert(ApplyVisionCommand());
    assert(double_yaw.world_selected);
    assert(!GimbalVisionFireAllowed());
    double_yaw.rc.rc.s[RC_SW_LEFT]=RC_SW_UP;
    assert(!ApplyVisionCommand());

    puts("PASS vision integration: search world-goal latch, world v/a, stale hold and IMU fault");
}
