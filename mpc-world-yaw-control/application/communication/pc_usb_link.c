#include "pc_usb_link.h"

#include "main.h"
#include "bsp_log.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

volatile PcUsbDebug g_pc_usb_debug;

#if PC_LINK_ENABLE
#include "IMU.h"
#include "bsp_dwt.h"
#define PC_USB_RX_CAPACITY 512U
#define PC_USB_TX_PERIOD_MS 2U

static uint8_t rx_queue[PC_USB_RX_CAPACITY];
static uint32_t rx_time[PC_USB_RX_CAPACITY];
static uint64_t rx_mono_us[PC_USB_RX_CAPACITY];
static volatile uint16_t write_pos, read_pos;
static volatile bool ready, reset_requested, nav_session_reset_requested;
static volatile bool host_clock_synced;
static int64_t host_clock_offset_ns;
static volatile bool revoke_latency_pending;
static uint64_t revoke_trigger_us;
static SpVisionParser vision_parser;
static Nv1Receiver nv1_rx;
static uint32_t current_sp_rx_ms;
static PcUsbSnapshot published;
static SpGimbalState state;
static bool state_ready;
static uint8_t tx[SP_VISION_TX_BYTES];
static uint32_t last_tx;
static uint32_t last_log;

/* 通过 CRC 的 37B SP 帧同步转交原视觉解析函数，保持字段与语义完全不变。 */
static void OnSp37Frame(const uint8_t frame[NV1_SP_FRAME_BYTES])
{
    SpVisionParserFeed(&vision_parser, frame, NV1_SP_FRAME_BYTES, current_sp_rx_ms);
}

uint64_t PcUsbReadHostTimeNs(uint64_t mono_us)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool synced = host_clock_synced;
    const int64_t offset = host_clock_offset_ns;
    __set_PRIMASK(mask);

    if (!synced) return 0ULL;
    const uint64_t mono_ns = mono_us * 1000ULL;
    if (offset >= 0) {
        return mono_ns + (uint64_t)offset;
    }
    const uint64_t neg = (uint64_t)(-(offset + 1)) + 1ULL;
    if (mono_ns <= neg) return 0ULL;
    return mono_ns - neg;
}

void PcUsbSetHostClockOffsetNs(int64_t offset_ns)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    host_clock_offset_ns = offset_ns;
    host_clock_synced = true;
    __set_PRIMASK(mask);
}

void PcUsbClearHostClockSync(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    host_clock_synced = false;
    host_clock_offset_ns = 0;
    published.nav_clock_synced = false;
    __set_PRIMASK(mask);
}

void PcUsbResetNavSession(void)
{
    nav_session_reset_requested = true;
}

/* INS 已在 board_rotate 后对齐机械 FLU，上行直接发解算四元数。 */
static void CopyVisionGimbalQuaternion(float out[4], const float solver_q[4])
{
    memcpy(out, solver_q, 4U * sizeof(float));
}

void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{
    if (!ready || bytes == NULL || reset_requested) return;
    const unsigned free_bytes =
        (read_pos + PC_USB_RX_CAPACITY - write_pos - 1U) % PC_USB_RX_CAPACITY;
    if (len > free_bytes) {
        ++g_pc_usb_debug.rx_overflows;
        reset_requested = true;
        return;
    }
    const uint32_t now = HAL_GetTick();
    const uint64_t received_us = DWT_GetTimeline_us();
    uint16_t write = write_pos;
    for (uint32_t i = 0; i < len; ++i) {
        rx_queue[write] = bytes[i];
        rx_time[write] = now;
        rx_mono_us[write] = received_us;
        write = (write + 1U) % PC_USB_RX_CAPACITY;
    }
    __DMB();
    write_pos = write;
    g_pc_usb_debug.rx_bytes += len;
}

void PcUsbDisconnectISR(void)
{
    reset_requested = true;
    PcUsbResetNavSession();
}
void PcUsbRearmErrorISR(void) { ++g_pc_usb_debug.rx_rearm_errors; }
void PcUsbLineCodingISR(uint32_t baud) { g_pc_usb_debug.line_baud = baud; }

void PcUsbInit(void)
{
    DWT_Init();
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ready = false;
    write_pos = read_pos = 0U;
    reset_requested = false;
    nav_session_reset_requested = false;
    host_clock_synced = false;
    host_clock_offset_ns = 0;
    revoke_latency_pending = false;
    revoke_trigger_us = 0ULL;
    SpVisionParserInit(&vision_parser);
    nv1_init(&nv1_rx);
    current_sp_rx_ms = 0U;
    memset(&published, 0, sizeof(published));
    memset((void *)&g_pc_usb_debug, 0, sizeof(g_pc_usb_debug));
    state_ready = false;
    last_tx = 0U;
    last_log = 0U;
    ready = true;
    __set_PRIMASK(mask);
}

/* 放行 mode=1（瞄准）、mode=2（瞄准并发弹）与 mode=3（全向搜寻）作为有效视觉指令。 */
static bool PcUsbCommandAccepted(uint8_t mode)
{
    return mode == SP_VISION_AIM || mode == SP_VISION_AIM_FIRE ||
           mode == SP_VISION_SEARCH;
}

void PcUsbRead(PcUsbSnapshot *out)
{
    if (out == NULL) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = published;
    if (nav_session_reset_requested) out->nav_valid = false;
    if (reset_requested) memset(out, 0, sizeof(*out));
    __set_PRIMASK(mask);

    const uint32_t now = HAL_GetTick();
    const uint64_t mono_us = DWT_GetTimeline_us();
    const uint64_t host_ns = PcUsbReadHostTimeNs(mono_us);
    /* 视觉与导航共享物理口，但超时彼此独立，避免一方断流抹掉另一方。 */
    if (!out->online ||
        (uint32_t)(now - out->command_received_ms) >= SP_VISION_TIMEOUT_MS) {
        out->online = false;
        out->command_valid = false;
        memset(&out->command, 0, sizeof(out->command));
    } else {
        out->command_valid = PcUsbCommandAccepted(out->command.mode);
    }
    out->nav_clock_synced = (host_ns != 0ULL);
    if (!out->nav_valid || mono_us >= out->nav_local_deadline_us) {
        out->nav_valid = false;
        out->nav_vx = 0.0f;
        out->nav_vy = 0.0f;
    }
}

int PcUsbReadNavVelocity(float *vx_gimbal, float *vy_gimbal)
{
    if (vx_gimbal != NULL) *vx_gimbal = 0.0f;
    if (vy_gimbal != NULL) *vy_gimbal = 0.0f;

    PcUsbSnapshot snap;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    snap = published;
    const bool resetting = reset_requested || nav_session_reset_requested;
    const bool pending_revoke = revoke_latency_pending;
    const uint64_t trigger_us = revoke_trigger_us;
    __set_PRIMASK(mask);

    const uint64_t mono_us = DWT_GetTimeline_us();
    const bool expired =
        resetting || !snap.nav_valid || mono_us >= snap.nav_local_deadline_us;
    if (expired) {
        if (pending_revoke) {
            const uint32_t lat =
                mono_us >= trigger_us ? (uint32_t)(mono_us - trigger_us) : 0U;
            const uint32_t m2 = __get_PRIMASK();
            __disable_irq();
            g_pc_usb_debug.nv1_revoke_latency_us = lat;
            revoke_latency_pending = false;
            __set_PRIMASK(m2);
        } else if (snap.nav_valid && snap.nav_local_deadline_us != 0ULL &&
                   mono_us >= snap.nav_local_deadline_us) {
            /* 硬断流在底盘控制周期首次触发截止：记录超期到归零的微秒延迟。 */
            g_pc_usb_debug.nv1_revoke_latency_us =
                (uint32_t)(mono_us - snap.nav_local_deadline_us);
        }
        return 0;
    }
    if (vx_gimbal != NULL) *vx_gimbal = snap.nav_vx;
    if (vy_gimbal != NULL) *vy_gimbal = snap.nav_vy;
    return 1;
}

void PcUsbSetState(const SpGimbalState *new_state)
{
    uint8_t check[SP_VISION_TX_BYTES];
    if (!SpVisionEncodeState(new_state, check)) return;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    state = *new_state;
    state_ready = true;
    __set_PRIMASK(mask);
}

void PcUsbTaskStep(void)
{
    if (!ready) return;
    if (reset_requested || nav_session_reset_requested) {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        /* 先丢弃共用队列和半帧。仅断开重连或明确的新会话允许序号回退。 */
        read_pos = write_pos;
        if (nav_session_reset_requested) {
            nv1_reset_session(&nv1_rx);
            published.nav_seq = 0U;
        } else {
            nv1_rx.used = 0U;
            nv1_revoke_active(&nv1_rx);
        }
        if (reset_requested) {
            SpVisionParserInit(&vision_parser);
            memset(&published, 0, sizeof(published));
            state_ready = false;
        }
        published.nav_valid = false;
        published.nav_vx = 0.0f;
        published.nav_vy = 0.0f;
        published.nav_expires_ns = 0ULL;
        published.nav_local_deadline_us = 0ULL;
        revoke_latency_pending = false;
        reset_requested = false;
        nav_session_reset_requested = false;
        __set_PRIMASK(mask);
    }

    const bool was_nav_active = nv1_rx.active;
    const uint64_t prev_deadline_us = nv1_rx.active_local_deadline_us;
    uint64_t rx_revoke_us = 0ULL;
    for (unsigned count = 0U;
         count < PC_USB_RX_CAPACITY && read_pos != write_pos; ++count) {
        const uint16_t read = read_pos;
        __DMB();
        const uint8_t byte = rx_queue[read];
        const uint32_t received = rx_time[read];
        const uint64_t received_us = rx_mono_us[read];
        __DMB();
        read_pos = (read + 1U) % PC_USB_RX_CAPACITY;
        current_sp_rx_ms = received;
        const uint64_t mono_us = DWT_GetTimeline_us();
        const bool active_before = nv1_rx.active;
        (void)nv1_feed(&nv1_rx, byte, received_us, mono_us, OnSp37Frame);
        if (active_before && !nv1_rx.active) {
            rx_revoke_us = received_us;
        }
    }

    const uint32_t now = HAL_GetTick();
    const uint64_t now_mono_us = DWT_GetTimeline_us();
    const uint64_t now_host_ns = PcUsbReadHostTimeNs(now_mono_us);
    float nv_vx = 0.0f, nv_vy = 0.0f;
    const bool nv_valid =
        (nv1_velocity(&nv1_rx, now_mono_us, &nv_vx, &nv_vy) != 0);
    if (was_nav_active && !nv_valid) {
        const uint64_t trig_us =
            rx_revoke_us != 0ULL ? rx_revoke_us :
            (prev_deadline_us != 0ULL && now_mono_us >= prev_deadline_us ?
             prev_deadline_us : now_mono_us);
        const uint32_t m_rev = __get_PRIMASK();
        __disable_irq();
        revoke_trigger_us = trig_us;
        revoke_latency_pending = true;
        __set_PRIMASK(m_rev);
    }

    PcUsbSnapshot next = {0};
    next.online = SpVisionCommandRead(&vision_parser, now, &next.command);
    next.command_valid = next.online && PcUsbCommandAccepted(next.command.mode);
    next.command_received_ms = vision_parser.command_ms;
    next.command_count = vision_parser.command_count;
    next.nav_valid = nv_valid;
    next.nav_vx = nv_vx;
    next.nav_vy = nv_vy;
    next.nav_expires_ns = nv_valid ? nv1_rx.active_expires_ns : 0ULL;
    next.nav_local_deadline_us = nv_valid ? nv1_rx.active_local_deadline_us : 0ULL;
    next.nav_seq = nv1_rx.last_valid_seq;
    next.nav_count = nv1_rx.nv_frames;
    next.nav_clock_synced = (now_host_ns != 0ULL);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    published = next;
    __set_PRIMASK(mask);

    g_pc_usb_debug.command_frames = vision_parser.command_count;
    g_pc_usb_debug.nav_frames = nv1_rx.nv_frames;
    g_pc_usb_debug.crc_errors =
        vision_parser.crc_errors + nv1_rx.sp_crc_errors + nv1_rx.nv_crc_errors;
    g_pc_usb_debug.invalid_frames =
        vision_parser.invalid_frames + nv1_rx.nv_rejected;
    g_pc_usb_debug.nv1_sp_frames = nv1_rx.sp_frames;
    g_pc_usb_debug.nv1_nv_frames = nv1_rx.nv_frames;
    g_pc_usb_debug.nv1_revoke_frames = nv1_rx.nv_revoke_frames;
    g_pc_usb_debug.nv1_sp_crc_errors = nv1_rx.sp_crc_errors;
    g_pc_usb_debug.nv1_nv_crc_errors = nv1_rx.nv_crc_errors;
    g_pc_usb_debug.nv1_rejected = nv1_rx.nv_rejected;
    g_pc_usb_debug.nv1_last_valid_seq = nv1_rx.last_valid_seq;
    g_pc_usb_debug.nv1_clock_synced = next.nav_clock_synced ? 1U : 0U;

    if ((uint32_t)(now - last_log) >= 1000U) {
        last_log = now;
        LOGINFO("[vision] online=%u mode=%u nav=%u rx=%lu frame=%lu navf=%lu crc=%lu invalid=%lu overflow=%lu rearm=%lu tx=%lu busy=%lu baud=%lu",
            (unsigned)next.online, (unsigned)next.command.mode,
            (unsigned)next.nav_valid,
            (unsigned long)g_pc_usb_debug.rx_bytes,
            (unsigned long)g_pc_usb_debug.command_frames,
            (unsigned long)g_pc_usb_debug.nav_frames,
            (unsigned long)g_pc_usb_debug.crc_errors,
            (unsigned long)g_pc_usb_debug.invalid_frames,
            (unsigned long)g_pc_usb_debug.rx_overflows,
            (unsigned long)g_pc_usb_debug.rx_rearm_errors,
            (unsigned long)g_pc_usb_debug.tx_started,
            (unsigned long)g_pc_usb_debug.tx_busy,
            (unsigned long)g_pc_usb_debug.line_baud);
        LOGINFO("[nv1] sync=%u vld=%u sp=%lu nv=%lu rev=%lu crc=%lu/%lu rej=%lu seq=%lu rlat=%luus gv=%ld,%ld",
            (unsigned)next.nav_clock_synced,
            (unsigned)next.nav_valid,
            (unsigned long)nv1_rx.sp_frames,
            (unsigned long)nv1_rx.nv_frames,
            (unsigned long)nv1_rx.nv_revoke_frames,
            (unsigned long)nv1_rx.sp_crc_errors,
            (unsigned long)nv1_rx.nv_crc_errors,
            (unsigned long)nv1_rx.nv_rejected,
            (unsigned long)nv1_rx.last_valid_seq,
            (unsigned long)g_pc_usb_debug.nv1_revoke_latency_us,
            (long)(nv_vx * 1000.0f),
            (long)(nv_vy * 1000.0f));
    }

    if ((uint32_t)(now - last_tx) < PC_USB_TX_PERIOD_MS) return;
    last_tx = now;
    SpGimbalState snapshot;
    mask = __get_PRIMASK();
    __disable_irq();
    const bool have_state = state_ready;
    snapshot = state;
    __set_PRIMASK(mask);
    if (!have_state) return;
    /* Euler yaw/pitch/rates are published by the gimbal loop with real pitch/small
     * joints (PublishPcPose). Do NOT re-observe with joint=0 here — that breaks
     * TX after board remount and fights the joint-aware pose used for control.
     * Only refresh the quaternion to the mechanical FLU frame for MiniPC. */
    IMUAttitude_t attitude;
    if (IMU_ReadAttitude(&attitude)) {
        CopyVisionGimbalQuaternion(snapshot.q, attitude.q);
    } else {
        float solver_q[4];
        memcpy(solver_q, snapshot.q, sizeof(solver_q));
        CopyVisionGimbalQuaternion(snapshot.q, solver_q);
    }
    if (!SpVisionEncodeState(&snapshot, tx)) return;

    mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL) {
        ++g_pc_usb_debug.tx_not_ready;
    } else if (cdc->TxState != 0U) {
        ++g_pc_usb_debug.tx_busy;
    } else {
        const uint8_t result = CDC_Transmit_FS(tx, SP_VISION_TX_BYTES);
        if (result == USBD_OK) ++g_pc_usb_debug.tx_started;
        else if (result == USBD_BUSY) ++g_pc_usb_debug.tx_busy;
        else ++g_pc_usb_debug.tx_not_ready;
    }
    __set_PRIMASK(mask);
}

#else
void PcUsbReceiveISR(const uint8_t *bytes, uint32_t len)
{ (void)bytes; (void)len; }
void PcUsbDisconnectISR(void) {}
void PcUsbRearmErrorISR(void) {}
void PcUsbLineCodingISR(uint32_t baud) { (void)baud; }
void PcUsbInit(void) {}
void PcUsbTaskStep(void) {}
void PcUsbRead(PcUsbSnapshot *out)
{ if (out != NULL) memset(out, 0, sizeof(*out)); }
int PcUsbReadNavVelocity(float *vx_gimbal, float *vy_gimbal)
{
    if (vx_gimbal != NULL) *vx_gimbal = 0.0f;
    if (vy_gimbal != NULL) *vy_gimbal = 0.0f;
    return 0;
}
void PcUsbSetHostClockOffsetNs(int64_t offset_ns) { (void)offset_ns; }
void PcUsbClearHostClockSync(void) {}
uint64_t PcUsbReadHostTimeNs(uint64_t mono_us) { (void)mono_us; return 0ULL; }
void PcUsbResetNavSession(void) {}
void PcUsbSetState(const SpGimbalState *new_state) { (void)new_state; }
#endif