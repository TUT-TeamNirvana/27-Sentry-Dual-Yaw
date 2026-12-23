/* 独立测试文件：哨兵导航 NV1 协议拆包、双时钟、安全校验与一次坐标变换单元测试。
 * 覆盖交接文档第 2、3、4、6、7 节全部验收向量与边界条件。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "nv1_protocol.h"

#define TEST_PI 3.14159265358979323846f

static bool NearF(float a, float b)
{
    return fabsf(a - b) < 1e-4f;
}

/* 交接文档第 6 节：离线测试向量 A（有效速度 +0.50, -0.25） */
static const uint8_t VECTOR_A[NV1_FRAME_BYTES] = {
    0x4E, 0x56, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xB4, 0x93, 0x76, 0xE2, 0xFA, 0x18,
    0x00, 0xE1, 0xA9, 0x99, 0x76, 0xE2, 0xFA, 0x18,
    0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x80, 0xBE,
    0x0A, 0xDD
};

/* 交接文档第 6 节：离线测试向量 B（撤销帧） */
static const uint8_t VECTOR_B[NV1_FRAME_BYTES] = {
    0x4E, 0x56, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x00, 0x2D, 0xE5, 0x94, 0x76, 0xE2, 0xFA, 0x18,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x4D, 0x76
};

static uint32_t sp_callback_count = 0U;
static uint8_t last_sp_mode = 0U;

static void OnTestSp37(const uint8_t frame[NV1_SP_FRAME_BYTES])
{
    assert(frame[0] == 'S' && frame[1] == 'P');
    assert(verify_CRC16_check_sum((uint8_t *)frame, NV1_SP_FRAME_BYTES) != 0U);
    ++sp_callback_count;
    last_sp_mode = frame[2];
}

static void BuildSp37(uint8_t out[NV1_SP_FRAME_BYTES], uint8_t mode)
{
    memset(out, 0, NV1_SP_FRAME_BYTES);
    out[0] = 'S';
    out[1] = 'P';
    out[2] = mode;
    append_CRC16_check_sum(out, NV1_SP_FRAME_BYTES);
}

static void WriteU32Le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void WriteU64Le(uint8_t *p, uint64_t v)
{
    WriteU32Le(p, (uint32_t)(v & 0xFFFFFFFFULL));
    WriteU32Le(p + 4U, (uint32_t)(v >> 32));
}

static void WriteFloatLe(uint8_t *p, float v)
{
    uint32_t bits = 0U;
    memcpy(&bits, &v, sizeof(bits));
    WriteU32Le(p, bits);
}

static void BuildNv1(uint8_t out[NV1_FRAME_BYTES], uint8_t version, uint8_t valid,
                     uint32_t seq, uint64_t stamp_ns, uint64_t expires_ns,
                     float vx, float vy)
{
    memset(out, 0, NV1_FRAME_BYTES);
    out[0] = NV1_HEAD_0;
    out[1] = NV1_HEAD_1;
    out[2] = version;
    out[3] = valid;
    WriteU32Le(out + 4U, seq);
    WriteU64Le(out + 8U, stamp_ns);
    WriteU64Le(out + 16U, expires_ns);
    WriteFloatLe(out + 24U, vx);
    WriteFloatLe(out + 28U, vy);
    append_CRC16_check_sum(out, NV1_FRAME_BYTES);
}

static int FeedSlice(Nv1Receiver *rx, const uint8_t *data, size_t len,
                     uint64_t host_ns, uint64_t mono_us)
{
    int last_rc = 0;
    for (size_t i = 0U; i < len; ++i) {
        int rc = nv1_feed(rx, data[i], host_ns, mono_us, OnTestSp37);
        if (rc != 0) last_rc = rc;
    }
    return last_rc;
}

int main(void)
{
    /* 1. CRC16 标准向量验证："123456789" -> 0x6F91 */
    uint8_t crc_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(get_CRC16_check_sum(crc_vec, 9U, 0xFFFFU) == 0x6F91U);

    /* 2. 向量 A + 向量 B 完整流程 */
    Nv1Receiver rx;
    nv1_init(&rx);
    const uint64_t host_a = 1800000000010000000ULL;
    const uint64_t mono_a = 10000ULL;
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    assert(rx.active_local_deadline_us == 100000ULL);
    float vx = 0.0f, vy = 0.0f;
    assert(nv1_velocity(&rx, host_a, mono_a, &vx, &vy) == 1);
    assert(NearF(vx, 0.50f) && NearF(vy, -0.25f));

    const uint64_t host_b = 1800000000030000000ULL;
    const uint64_t mono_b = 30000ULL;
    assert(FeedSlice(&rx, VECTOR_B, sizeof(VECTOR_B), host_b, mono_b) == 1);
    assert(nv1_velocity(&rx, host_b, mono_b, &vx, &vy) == 0);
    assert(vx == 0.0f && vy == 0.0f);

    /* 3. 独立测试断流：只输入 A，在 mono_us=99999 仍有效，在 mono_us=100000 立即失效 */
    nv1_init(&rx);
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    assert(nv1_velocity(&rx, 1800000000099999000ULL, 99999ULL, &vx, &vy) == 1);
    assert(nv1_velocity(&rx, 1800000000099999000ULL, 100000ULL, &vx, &vy) == 0);
    assert(vx == 0.0f && vy == 0.0f);

    /* 4. 混合拆包：SP + A + SP + B 拼接 */
    nv1_init(&rx);
    sp_callback_count = 0U;
    uint8_t sp1[NV1_SP_FRAME_BYTES], sp2[NV1_SP_FRAME_BYTES];
    BuildSp37(sp1, 1U);
    BuildSp37(sp2, 2U);
    assert(FeedSlice(&rx, sp1, sizeof(sp1), host_a, mono_a) == 2);
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    assert(FeedSlice(&rx, sp2, sizeof(sp2), host_a, mono_a) == 2);
    assert(sp_callback_count == 2U && last_sp_mode == 2U);
    assert(nv1_velocity(&rx, host_a, mono_a, &vx, &vy) == 1);
    assert(FeedSlice(&rx, VECTOR_B, sizeof(VECTOR_B), host_b, mono_b) == 1);
    assert(nv1_velocity(&rx, host_b, mono_b, &vx, &vy) == 0);

    /* 5. 异常恢复：修改 A 的一个速度字节但保留原 CRC，随后紧跟完整 SP */
    nv1_init(&rx);
    sp_callback_count = 0U;
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    assert(nv1_velocity(&rx, host_a, mono_a, &vx, &vy) == 1);
    uint8_t bad_a[NV1_FRAME_BYTES];
    memcpy(bad_a, VECTOR_A, sizeof(bad_a));
    bad_a[24] ^= 0x01U;
    assert(FeedSlice(&rx, bad_a, sizeof(bad_a), host_b, mono_b) == -1);
    assert(rx.nv_crc_errors == 1U);
    assert(nv1_velocity(&rx, host_b, mono_b, &vx, &vy) == 0); /* 损坏 NV 立即撤销 */
    assert(FeedSlice(&rx, sp2, sizeof(sp2), host_b, mono_b) == 2);
    assert(sp_callback_count == 1U);

    /* 5b. 假 'S''P' 3字节噪声后紧跟完整 34B 向量 A：最后一个字节到达时同拍直接滑窗解出 A */
    nv1_init(&rx);
    const uint8_t fake_sp_prefix[3] = {'S', 'P', 0xFF};
    assert(FeedSlice(&rx, fake_sp_prefix, sizeof(fake_sp_prefix), host_a, mono_a) == 0);
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    assert(rx.sp_crc_errors == 1U);
    assert(nv1_velocity(&rx, host_a, mono_a, &vx, &vy) == 1);
    assert(NearF(vx, 0.50f) && NearF(vy, -0.25f));

    /* 6. 合法性检查：NaN、Inf、超 1 m/s 速度（CRC 正确）均拒绝且撤销 */
    uint8_t frame[NV1_FRAME_BYTES];
    nv1_init(&rx);
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), host_a, mono_a) == 1);
    BuildNv1(frame, NV1_VERSION, 1U, 2U,
             1800000000020000000ULL, 1800000000120000000ULL, NAN, 0.0f);
    assert(FeedSlice(&rx, frame, sizeof(frame), host_b, mono_b) == -1);
    assert(nv1_velocity(&rx, host_b, mono_b, &vx, &vy) == 0);

    BuildNv1(frame, NV1_VERSION, 1U, 3U,
             1800000000030000000ULL, 1800000000130000000ULL, INFINITY, 0.0f);
    assert(FeedSlice(&rx, frame, sizeof(frame), host_b, mono_b) == -1);

    BuildNv1(frame, NV1_VERSION, 1U, 4U,
             1800000000040000000ULL, 1800000000140000000ULL, 0.8f, 0.8f);
    assert(FeedSlice(&rx, frame, sizeof(frame), host_b, mono_b) == -1);

    /* 7. 失同步（host_ns=0）、重复序号、乱序序号、回绕序号 */
    nv1_init(&rx);
    assert(FeedSlice(&rx, VECTOR_A, sizeof(VECTOR_A), 0ULL, mono_a) == -1);
    assert(nv1_velocity(&rx, 0ULL, mono_a, &vx, &vy) == 0);

    nv1_init(&rx);
    BuildNv1(frame, NV1_VERSION, 1U, 0xFFFFFFFFU,
             1800000000000000000ULL, 1800000000100000000ULL, 0.5f, 0.0f);
    assert(FeedSlice(&rx, frame, sizeof(frame), host_a, mono_a) == 1);
    /* 重复序号被拒绝 */
    assert(FeedSlice(&rx, frame, sizeof(frame), host_a + 1000000ULL, mono_a + 1000ULL) == -1);
    /* 自然回绕到 0 被接受 */
    BuildNv1(frame, NV1_VERSION, 1U, 0U,
             1800000000020000000ULL, 1800000000120000000ULL, 0.25f, 0.0f);
    assert(FeedSlice(&rx, frame, sizeof(frame), host_b, mono_b) == 1);
    assert(nv1_velocity(&rx, host_b, mono_b, &vx, &vy) == 1);
    assert(NearF(vx, 0.25f) && NearF(vy, 0.0f));

    /* 8. 第 3 节 5 组坐标变换角度表验证 */
    float bx = 0.0f, by = 0.0f;
    assert(nv1_gimbal_to_base(0.0f, 0.5f, 0.0f, &bx, &by) && NearF(bx, 0.5f) && NearF(by, 0.0f));
    assert(nv1_gimbal_to_base(0.0f, 0.0f, 0.5f, &bx, &by) && NearF(bx, 0.0f) && NearF(by, 0.5f));
    assert(nv1_gimbal_to_base(TEST_PI * 0.5f, 0.5f, 0.0f, &bx, &by) && NearF(bx, 0.0f) && NearF(by, 0.5f));
    assert(nv1_gimbal_to_base(-TEST_PI * 0.5f, 0.5f, 0.0f, &bx, &by) && NearF(bx, 0.0f) && NearF(by, -0.5f));
    assert(nv1_gimbal_to_base(TEST_PI, 0.5f, 0.0f, &bx, &by) && NearF(bx, -0.5f) && NearF(by, 0.0f));

    printf("PASS NV1 protocol & coordinate transform tests\n");
    return 0;
}
