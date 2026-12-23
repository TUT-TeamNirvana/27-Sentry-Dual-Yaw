#ifndef PC_USB_LINK_H
#define PC_USB_LINK_H
#include "robot_param.h"
#include "nv1_protocol.h"
#include "pc_vision.h"
#include "sp_vision_protocol.h"

typedef struct {
    /* 视觉（SpVision 'S''P' 帧） */
    bool online;
    bool command_valid;
    SpVisionCommand command;
    uint32_t command_received_ms;
    uint32_t command_count;
    /* 导航（NV1 'N''V' 34B 帧，与视觉字段分离） */
    bool nav_valid;
    float nav_vx;
    float nav_vy;
    uint64_t nav_expires_ns;
    uint64_t nav_local_deadline_us;
    uint32_t nav_seq;
    uint32_t nav_count;
    bool nav_clock_synced;
} PcUsbSnapshot;
typedef struct {
    uint32_t rx_bytes, rx_overflows, command_frames, nav_frames;
    uint32_t crc_errors, invalid_frames, tx_started, tx_busy, tx_not_ready;
    uint32_t rx_rearm_errors, line_baud;
    /* NV1 台架验收统计 */
    uint32_t nv1_sp_frames, nv1_nv_frames, nv1_revoke_frames;
    uint32_t nv1_sp_crc_errors, nv1_nv_crc_errors, nv1_rejected;
    uint32_t nv1_last_valid_seq;
    uint32_t nv1_revoke_latency_us;
    uint8_t nv1_clock_synced;
} PcUsbDebug;
extern volatile PcUsbDebug g_pc_usb_debug;
/* CDC回调只入队；所有CRC和弹道计算均在USB任务中进行。 */
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len);
void PcUsbDisconnectISR(void);
void PcUsbRearmErrorISR(void);
void PcUsbLineCodingISR(uint32_t baud);
void PcUsbInit(void);
void PcUsbTaskStep(void);
/* 读取一致快照；视觉与导航各自按自身时钟独立过期，互不抹掉对方。 */
void PcUsbRead(PcUsbSnapshot *out);
/* 底盘控制周期读取 NV1 云台水平系平移速度（本地接收期限检查，失效立即清零并返回 0）。 */
int PcUsbReadNavVelocity(float *vx_gimbal, float *vy_gimbal);
/* 仅供诊断的时基映射接口：默认未同步（host_ns=0）；外部对时完成后写入 offset_ns = host_ns - mono_us*1000。 */
void PcUsbSetHostClockOffsetNs(int64_t offset_ns);
void PcUsbClearHostClockSync(void);
uint64_t PcUsbReadHostTimeNs(uint64_t mono_us);
/* 仅在停车禁止运动、发送端排空旧数据并确认新会话后调用。USB 任务清队并重置序号后再恢复发送。 */
void PcUsbResetNavSession(void);
void PcUsbSetState(const SpGimbalState *state);
#endif