/* Adapted from basic_framework_LIF master_process.c (MIT; see doc/LIF_LICENSE.txt).
 * 移植范围：匀速预测、装甲板几何、阻力弹道反解；不包含原电机/开火代码。
 * 修正角度绕回、非法数组索引、前馈量纲、数学域和不收敛结果发布问题。 */
#include "pc_vision.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f

static float Wrap(float x) { return remainderf(x,2*PI_F); }
PcAimConfig PcAimDefaults(void)
{
    /* LIF的小弹丸阻力系数仅为初值；机械偏移/偏角不照搬另一台机器人。 */
    return (PcAimConfig){.bullet_speed=22.5f,.drag_k=0.019f,.gravity=9.8f,
        .fixed_latency_s=0.015f,.max_pitch_rad=0.8f,.max_range_m=10,
        .convergence_m=0.001f};
}
static bool ConfigValid(const PcAimConfig *c)
{
    return c && isfinite(c->bullet_speed) && c->bullet_speed>=1 && c->bullet_speed<=50 &&
        isfinite(c->drag_k) && c->drag_k>=0 && c->drag_k<=1 &&
        isfinite(c->gravity) && c->gravity>0 && c->gravity<=20 &&
        isfinite(c->fixed_latency_s) && c->fixed_latency_s>=0 && c->fixed_latency_s<=1 &&
        isfinite(c->muzzle_forward_m) && fabsf(c->muzzle_forward_m)<=1 &&
        isfinite(c->muzzle_up_m) && fabsf(c->muzzle_up_m)<=1 &&
        isfinite(c->pitch_bias_rad) && fabsf(c->pitch_bias_rad)<=0.3f &&
        isfinite(c->max_pitch_rad) && c->max_pitch_rad>0 && c->max_pitch_rad<=1.2f &&
        isfinite(c->max_range_m) && c->max_range_m>0 && c->max_range_m<=30 &&
        isfinite(c->convergence_m) && c->convergence_m>=0.0001f && c->convergence_m<=0.05f;
}
/* 给定物理仰角，计算到达水平距离时的高度。Z向上，时间为秒。
 * 与LIF相同的水平指数阻力+上升段阻力/下降段重力近似，不声称是完整流体模型。 */
static bool Height(const PcAimConfig *c, float distance, float theta, float *z, float *time)
{
    float ct=cosf(theta), st=sinf(theta);
    float x=distance-(ct*c->muzzle_forward_m-st*c->muzzle_up_m);
    if (x<=0.01f) return false;
    float t=c->drag_k>1e-6f ? expm1f(c->drag_k*x)/(c->drag_k*c->bullet_speed*ct)
                                           : x/(c->bullet_speed*ct);
    if (!isfinite(t) || t<=0 || t>3) return false;
    float vz=c->bullet_speed*st;
    float h=vz*t-0.5f*c->gravity*t*t;
    if (c->drag_k>1e-6f && st>0.001f) {
        float kz=c->drag_k/st;
        float a=sqrtf(kz*c->gravity);
        float angle=atanf(sqrtf(kz/c->gravity)*vz);
        float up_time=angle/a;
        if (t<up_time) {
            float ratio=cosf(a*(up_time-t))/cosf(angle);
            if (ratio<=0) return false;
            h=logf(ratio)/kz;
        } else {
            float top=log1pf(kz*vz*vz/c->gravity)/(2*kz);
            h=top-0.5f*c->gravity*(t-up_time)*(t-up_time);
        }
    }
    *z=h+st*c->muzzle_forward_m+ct*c->muzzle_up_m;
    *time=t; return isfinite(*z);
}
/* 在约定的低弹道角度范围二分求根；不可达/未收敛就拒绝，不发布最后一次猜测。 */
static bool Ballistic(const PcAimConfig *c,float distance,float height,float *pitch,float *time)
{
    float lo=-c->max_pitch_rad, hi=c->max_pitch_rad, zl,zh,t;
    if (!Height(c,distance,lo,&zl,&t) || !Height(c,distance,hi,&zh,&t) || height<zl || height>zh) return false;
    for (unsigned i=0;i<30;++i) {
        float mid=(lo+hi)*0.5f, z;
        if (!Height(c,distance,mid,&z,&t)) return false;
        if (fabsf(z-height)<=c->convergence_m) {
            *pitch=mid+c->pitch_bias_rad; *time=t;
            return fabsf(*pitch)<=c->max_pitch_rad;
        }
        if (z<height) lo=mid; else hi=mid;
    }
    return false;
}
bool PcAimSolve(const PcTarget *t,const PcAimConfig *c,float age,PcAimResult *out)
{
    if (!out) return false;
    memset(out,0,sizeof(*out));
    if (!t || !t->tracking || !PcTargetValid(t) || !ConfigValid(c) ||
        !isfinite(age) || age<0 || age>=PC_TARGET_TIMEOUT_MS*0.001f) return false;
    float flight=hypotf(t->x,t->y)/c->bullet_speed;
    PcAimResult r={0};
    bool settled=false;
    for (unsigned iteration=0;iteration<8;++iteration) {
        float predict=age+t->latency_s+c->fixed_latency_s+flight;
        if (predict>3) return false;
        float x=t->x+t->vx*predict, y=t->y+t->vy*predict, z=t->z+t->vz*predict;
        float heading=Wrap(t->yaw+t->v_yaw*predict), view=atan2f(y,x);
        float best=INFINITY, armor_heading=0, radius=0;
        for (unsigned i=0;i<t->armors_num;++i) {
            float a=Wrap(heading+i*(2*PI_F/t->armors_num));
            float error=fabsf(Wrap(a-view));
            if (error<best) { best=error; r.armor_index=(uint8_t)i; armor_heading=a; }
        }
        radius=t->id==0 ? t->r1 : (r.armor_index%2 ? t->r2 : t->r1);
        r.aim_x=x-radius*cosf(armor_heading);
        r.aim_y=y-radius*sinf(armor_heading);
        r.aim_z=z+(r.armor_index%2 ? t->dz : 0);
        /* 沿用LIF高速目标瞄中心方向的策略，后续实测再决定是否启用更复杂切板。 */
        bool fast=fabsf(t->v_yaw)>3;
        float range=fast ? hypotf(x,y)-radius : hypotf(r.aim_x,r.aim_y);
        if (range<0.1f || range>c->max_range_m) return false;
        float next;
        if (!Ballistic(c,range,fast ? z : r.aim_z,&r.pitch,&next)) return false;
        r.yaw=fast ? view : atan2f(r.aim_y,r.aim_x);
        if (fast) { r.aim_x=range*cosf(view); r.aim_y=range*sinf(view); r.aim_z=z; }
        /* 视线角速度=(x*vy-y*vx)/(x²+y²)，含装甲板旋转产生的切向速度。 */
        float avx=t->vx+(fast ? 0 : radius*sinf(armor_heading)*t->v_yaw);
        float avy=t->vy-(fast ? 0 : radius*cosf(armor_heading)*t->v_yaw);
        float fx=fast ? x : r.aim_x, fy=fast ? y : r.aim_y;
        float d2=fx*fx+fy*fy;
        r.yaw_rate_ff=(fx*avy-fy*avx)/d2;
        r.flight_time_s=next;
        if (fabsf(next-flight)<0.001f) { settled=true; break; }
        flight=next;
    }
    if (!settled || !isfinite(r.yaw_rate_ff) || fabsf(r.yaw_rate_ff)>100) return false;
    r.valid=true; *out=r; return true;
}
