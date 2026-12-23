#ifndef PC_VISION_H
#define PC_VISION_H

#include "robot_param.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 默认不接管USB，也不计算自瞄。没有任何电机/开火执行接口。 */
#ifndef PC_LINK_ENABLE
#define PC_LINK_ENABLE 0

/* 文档约定：线上导航为 G 系；上板用底盘对地航向 yaw_B 转到 B 系。
 * vx_B = cos(yaw_B)*vx_G + sin(yaw_B)*vy_G
 * vy_B = -sin(yaw_B)*vx_G + cos(yaw_B)*vy_G
 * wz 绕竖直轴，G/B 同号，不旋转。非法输入时输出清零并返回 false。 */
bool PcNavGroundToBody(float yaw_body_rad, float vx_g, float vy_g, float wz_g,
                       float *vx_b, float *vy_b, float *wz_b);
#endif
#ifndef PC_AIM_ENABLE
#define PC_AIM_ENABLE 0

/* 文档约定：线上导航为 G 系；上板用底盘对地航向 yaw_B 转到 B 系。
 * vx_B = cos(yaw_B)*vx_G + sin(yaw_B)*vy_G
 * vy_B = -sin(yaw_B)*vx_G + cos(yaw_B)*vy_G
 * wz 绕竖直轴，G/B 同号，不旋转。非法输入时输出清零并返回 false。 */
bool PcNavGroundToBody(float yaw_body_rad, float vx_g, float vy_g, float wz_g,
                       float *vx_b, float *vy_b, float *wz_b);
#endif
#if PC_AIM_ENABLE && !PC_LINK_ENABLE
#error "PC_AIM_ENABLE requires PC_LINK_ENABLE"

/* 文档约定：线上导航为 G 系；上板用底盘对地航向 yaw_B 转到 B 系。
 * vx_B = cos(yaw_B)*vx_G + sin(yaw_B)*vy_G
 * vy_B = -sin(yaw_B)*vx_G + cos(yaw_B)*vy_G
 * wz 绕竖直轴，G/B 同号，不旋转。非法输入时输出清零并返回 false。 */
bool PcNavGroundToBody(float yaw_body_rad, float vx_g, float vy_g, float wz_g,
                       float *vx_b, float *vy_b, float *wz_b);
#endif
#define PC_TARGET_TIMEOUT_MS 100U
#define PC_NAV_TIMEOUT_MS 100U
#define PC_TARGET_BYTES 56U
#define PC_STATE_BYTES 28U
#define PC_NAV_BYTES 20U

/* 不使用C位域做线上编码。PC端采用小端IEEE754 float32。 */
typedef struct {
    bool tracking;
    uint8_t id, armors_num;
    float x, y, z, yaw;       /* 敌方中心；m、rad；坐标系需与PC约定 */
    float vx, vy, vz, v_yaw;  /* 敌方速度；m/s、rad/s，不是本车指令 */
    float r1, r2, dz, p, latency_s;
} PcTarget;

typedef struct {
    uint16_t sequence;
    bool enabled;
    /* MiniPC导航仅由上板消费；线上定义为G(地面/全局)系。 */
    float vx, vy, wz;
} PcNavigation;

typedef struct {
    uint8_t detect_color; /* LIF新协议：0红1蓝 */
    bool reset_tracker;
    float roll, pitch, yaw; /* rad；调用者显式提供云台坐标系，不自动读底盘IMU */
    float aim_x, aim_y, aim_z;
} PcState;

typedef struct {
    uint8_t bytes[PC_TARGET_BYTES];
    size_t used;
    uint32_t last_byte_ms;
    PcTarget target;
    PcNavigation nav;
    uint32_t target_ms, nav_ms;
    uint32_t target_count, nav_count, crc_errors, invalid_frames;
    bool target_seen, nav_seen;
} PcParser;

void PcParserInit(PcParser *p);
/* 仅USB任务调用；允许半包、多包、噪声和CRC错误后重新同步。 */
void PcParserFeed(PcParser *p, const uint8_t *data, size_t len, uint32_t now_ms);
bool PcTargetRead(const PcParser *p, uint32_t now_ms, PcTarget *out);
bool PcNavigationRead(const PcParser *p, uint32_t now_ms, PcNavigation *out);
bool PcTargetValid(const PcTarget *t);
bool PcStateEncode(const PcState *s, uint8_t out[PC_STATE_BYTES]);

typedef struct {
    float bullet_speed, drag_k, gravity;
    float fixed_latency_s, muzzle_forward_m, muzzle_up_m;
    float pitch_bias_rad, max_pitch_rad, max_range_m;
    float convergence_m;
} PcAimConfig;
typedef struct {
    bool valid; /* 只有解算有效性；绝不等同于允许开火 */
    float yaw, pitch; /* 几何约定：Z向上，Pitch抬头为正，rad */
    float yaw_rate_ff, flight_time_s;
    float aim_x, aim_y, aim_z;
    uint8_t armor_index;
} PcAimResult;
PcAimConfig PcAimDefaults(void);
/* 纯数学、无硬件副作用。弹道模型不收敛/目标非法时返回无效并清零结果。 */
bool PcAimSolve(const PcTarget *target, const PcAimConfig *config,
                float sample_age_s, PcAimResult *out);


/* 文档约定：线上导航为 G 系；上板用底盘对地航向 yaw_B 转到 B 系。
 * vx_B = cos(yaw_B)*vx_G + sin(yaw_B)*vy_G
 * vy_B = -sin(yaw_B)*vx_G + cos(yaw_B)*vy_G
 * wz 绕竖直轴，G/B 同号，不旋转。非法输入时输出清零并返回 false。 */
bool PcNavGroundToBody(float yaw_body_rad, float vx_g, float vy_g, float wz_g,
                       float *vx_b, float *vy_b, float *wz_b);
#endif
