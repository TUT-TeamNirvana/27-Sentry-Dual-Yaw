#ifndef NV1_PROTOCOL_H
#define NV1_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NV1_HEAD_0 0x4EU  /* 'N' */
#define NV1_HEAD_1 0x56U  /* 'V' */
#define NV1_VERSION 0x01U
#define NV1_FRAME_BYTES 34U
#define NV1_SP_FRAME_BYTES 37U
#define NV1_MAX_TTL_NS 100000000ULL /* 100 ms */
#define NV1_MAX_SPEED_M_S 2.5f

typedef void (*Nv1VisionHandler)(const uint8_t frame[NV1_SP_FRAME_BYTES]);

typedef struct {
    uint8_t version;
    uint8_t valid;
    uint32_t sequence;
    uint64_t stamp_ns;
    uint64_t expires_ns;
    float vx; /* 云台水平系前向 +X, m/s */
    float vy; /* 云台水平系左向 +Y, m/s */
} Nv1Command;

typedef struct {
    uint8_t buf[NV1_SP_FRAME_BYTES];
    uint64_t received_us[NV1_SP_FRAME_BYTES]; /* 滑窗重同步时保留原始接收时间 */
    size_t used;

    bool has_seq;
    uint32_t last_seq;
    uint64_t last_stamp_ns;

    bool active;
    uint64_t active_expires_ns;
    uint64_t active_local_deadline_us;
    float active_vx;
    float active_vy;

    /* 台架验收统计计数 */
    uint32_t sp_frames;
    uint32_t sp_crc_errors;
    uint32_t nv_frames;
    uint32_t nv_revoke_frames;
    uint32_t nv_crc_errors;
    uint32_t nv_rejected;
    uint32_t last_valid_seq;
} Nv1Receiver;

void nv1_init(Nv1Receiver *rx);
/* 仅在停车禁止运动、排空旧数据并确认新会话后调用；普通丢包禁止调用。 */
void nv1_reset_session(Nv1Receiver *rx);
/* 立即撤销当前有效导航输出（不重置序号基线）。 */
void nv1_revoke_active(Nv1Receiver *rx);

/* 单字节拆包入口：received_us 为该字节入队时间，mono_us 为同一时基的解析时间。
 * 返回 2=已分发完整 SP(37B)，1=已接收合法 NV(含撤销)，0=未成帧，-1=拒绝或 CRC 错。
 * on_sp37 在回调内同步消费已通过 CRC 的 37 字节原始帧，返回后指针失效。 */
int nv1_feed(Nv1Receiver *rx, uint8_t byte, uint64_t received_us, uint64_t mono_us,
             Nv1VisionHandler on_sp37);

/* 每个底盘控制周期调用一次：仅当本地接收期限未到且有效时返回 1，否则清零输出并返回 0。 */
int nv1_velocity(Nv1Receiver *rx, uint64_t mono_us,
                 float *vx, float *vy);

/* 云台水平系 (+X前/+Y左) → 车体系 (+X前/+Y左) 一次坐标变换。
 * theta_rad: 从底盘前向转到雷达随动 Yaw 前向的相对角（俯视逆时针为正，rad）。 */
bool nv1_gimbal_to_base(float theta_rad, float vx_gimbal, float vy_gimbal,
                        float *vx_base, float *vy_base);

#endif
