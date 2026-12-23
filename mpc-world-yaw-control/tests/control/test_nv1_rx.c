/* 独立 USB 链路测试。模拟本地时间和硬件，不改变固件代码。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "CRC8_CRC16.h"
#define PC_LINK_ENABLE 1
#define LOGINFO(...) ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __DMB() ((void)0)
#define DWT_Init() ((void)0)
static uint64_t now_us;
#define DWT_GetTimeline_us() now_us
#define HAL_GetTick() ((uint32_t)(now_us / 1000U))
typedef struct { float q[4]; } IMUAttitude_t;
#define IMU_ReadAttitude(a) ((void)(a), 0)
typedef struct { void *pClassData; int dev_state; } USBD_HandleTypeDef;
typedef struct { int TxState; } USBD_CDC_HandleTypeDef;
USBD_HandleTypeDef hUsbDeviceFS;
enum { USBD_OK, USBD_BUSY, USBD_STATE_CONFIGURED };
#define CDC_Transmit_FS(data,len) USBD_OK
#include "pc_usb_link.c"

static uint8_t frame[NV1_FRAME_BYTES];

static void MakeFrame(uint32_t seq, uint64_t ttl_ns, float vx)
{
    const uint64_t stamp = 1800000000000000000ULL + seq;
    const uint64_t end = ttl_ns ? stamp + ttl_ns : 0;
    const float vy = ttl_ns ? -0.25f : 0;
    frame[0] = 'N';
    frame[1] = 'V';
    frame[2] = NV1_VERSION;
    frame[3] = ttl_ns != 0;
    memcpy(frame + 4, &seq, 4);
    memcpy(frame + 8, &stamp, 8);
    memcpy(frame + 16, &end, 8);
    memcpy(frame + 24, &vx, 4);
    memcpy(frame + 28, &vy, 4);
    append_CRC16_check_sum(frame, sizeof(frame));
}

static void Check(bool valid)
{
    PcUsbSnapshot s;
    float vx, vy;
    PcUsbRead(&s);
    assert(s.nav_valid == valid);
    assert(PcUsbReadNavVelocity(&vx, &vy) == valid);
    assert(vx == (valid ? 0.5f : 0) && vy == (valid ? -0.25f : 0));
    assert(s.nav_vx == vx && s.nav_vy == vy);
}

static void Send(void)
{
    PcUsbReceiveISR(frame, sizeof(frame));
    PcUsbTaskStep();
}

int main(void)
{
    /* 跨越 32 位微秒边界，分包后以最后一个字节为准。 */
    now_us = UINT32_MAX - 50000ULL;
    PcUsbInit();
    MakeFrame(10, NV1_MAX_TTL_NS, 0.5f);
    PcUsbReceiveISR(frame, 33);
    now_us += 30000;
    PcUsbReceiveISR(frame + 33, 1);
    now_us += 80000;
    PcUsbTaskStep();
    Check(true);
    assert(!published.nav_clock_synced && published.nav_local_deadline_us == now_us + 20000);
    now_us += 19999;
    Send();
    MakeFrame(9, NV1_MAX_TTL_NS, 0.5f);
    Send();
    uint8_t sp[37] = {'S','P',1};
    append_CRC16_check_sum(sp, sizeof(sp));
    PcUsbReceiveISR(sp, sizeof(sp));
    PcUsbTaskStep();
    assert(g_pc_usb_debug.nv1_sp_frames == 1);
    Check(true);
    now_us++;
    Check(false);
    PcUsbTaskStep();
    Check(false);

    for (unsigned i = 0; i < 2; ++i) {
        MakeFrame(11 + i, NV1_MAX_TTL_NS, 0.5f);
        PcUsbReceiveISR(frame, sizeof(frame));
        now_us += 100000 + i * 50000;
        PcUsbTaskStep();
        Check(false);
        Send();
        Check(false);
    }
    MakeFrame(13, 1000000, 0.5f);
    Send();
    Check(true);
    now_us += 1000;
    Check(false);
    MakeFrame(14, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);
    MakeFrame(15, 0, 0);
    Send();
    Check(false);
    MakeFrame(16, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);
    frame[32] ^= 1;
    Send();
    Check(false);
    assert(g_pc_usb_debug.nv1_nv_crc_errors == 1);
    MakeFrame(17, NV1_MAX_TTL_NS + 1, 0.5f);
    Send();
    Check(false);
    MakeFrame(18, NV1_MAX_TTL_NS, NAN);
    Send();
    Check(false);
    MakeFrame(19, NV1_MAX_TTL_NS, 1.1f);
    Send();
    Check(false);

    /* 溢出不允许序号回退，明确重置清掉半帧及排队旧帧。 */
    MakeFrame(20, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);
    uint8_t overflow[PC_USB_RX_CAPACITY] = {0};
    PcUsbReceiveISR(overflow, sizeof(overflow));
    Check(false);
    PcUsbTaskStep();
    MakeFrame(1, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(false);
    MakeFrame(21, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);
    PcUsbReceiveISR(frame, 12);
    PcUsbTaskStep();
    PcUsbReceiveISR(frame, sizeof(frame));
    PcUsbResetNavSession();
    Check(false);
    PcUsbTaskStep();
    Check(false);
    assert(nv1_rx.used == 0 && !nv1_rx.has_seq);
    MakeFrame(1, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);
    PcUsbDisconnectISR();
    Check(false);
    PcUsbTaskStep();
    MakeFrame(0, NV1_MAX_TTL_NS, 0.5f);
    Send();
    Check(true);

    /* 假 SP 头导致延迟识别，不得用后到的字节给旧帧续期。 */
    MakeFrame(2, NV1_MAX_TTL_NS, 0.5f);
    PcUsbReceiveISR(sp, 2);
    PcUsbReceiveISR(frame, sizeof(frame));
    PcUsbTaskStep();
    now_us += 100000;
    PcUsbReceiveISR(sp, 1);
    PcUsbTaskStep();
    Check(false);
    assert(nv1_rx.last_seq == 2);
    puts("NV1 接收计时及会话测试通过");
    return 0;
}
