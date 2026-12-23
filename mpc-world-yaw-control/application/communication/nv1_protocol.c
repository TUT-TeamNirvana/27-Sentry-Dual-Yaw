#include "nv1_protocol.h"

#include "CRC8_CRC16.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4U && FLT_MANT_DIG == 24,
               "NV1 requires IEEE 754 binary32 float");

static uint32_t ReadU32Le(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static uint64_t ReadU64Le(const uint8_t *p)
{
    return (uint64_t)ReadU32Le(p) | ((uint64_t)ReadU32Le(p + 4U) << 32);
}

static float ReadFloatLe(const uint8_t *p)
{
    const uint32_t bits = ReadU32Le(p);
    float value = 0.0f;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void DropBytes(Nv1Receiver *rx, size_t count)
{
    if (count >= rx->used) {
        rx->used = 0U;
        return;
    }
    rx->used -= count;
    memmove(rx->received_us, rx->received_us + count, rx->used * sizeof(rx->received_us[0]));
    memmove(rx->buf, rx->buf + count, rx->used);
}

static void DrainNoisePrefix(Nv1Receiver *rx)
{
    while (rx->used > 0U) {
        const uint8_t b0 = rx->buf[0];
        if (b0 == (uint8_t)'S') {
            if (rx->used >= 2U && rx->buf[1] != (uint8_t)'P') {
                DropBytes(rx, 1U);
                continue;
            }
            break;
        }
        if (b0 == NV1_HEAD_0) {
            if (rx->used >= 2U && rx->buf[1] != NV1_HEAD_1) {
                DropBytes(rx, 1U);
                continue;
            }
            break;
        }
        DropBytes(rx, 1U);
    }
}

void nv1_init(Nv1Receiver *rx)
{
    if (rx == NULL) return;
    memset(rx, 0, sizeof(*rx));
}

void nv1_reset_session(Nv1Receiver *rx)
{
    if (rx == NULL) return;
    rx->used = 0U;
    rx->has_seq = false;
    rx->last_valid_seq = 0U;
    rx->last_seq = 0U;
    rx->last_stamp_ns = 0ULL;
    rx->active = false;
    rx->active_expires_ns = 0ULL;
    rx->active_local_deadline_us = 0ULL;
    rx->active_vx = 0.0f;
    rx->active_vy = 0.0f;
}

void nv1_revoke_active(Nv1Receiver *rx)
{
    if (rx == NULL) return;
    rx->active = false;
    rx->active_expires_ns = 0ULL;
    rx->active_local_deadline_us = 0ULL;
    rx->active_vx = 0.0f;
    rx->active_vy = 0.0f;
}

static bool SequenceIsNewer(uint32_t seq, uint32_t last_seq)
{
    const uint32_t delta = (uint32_t)(seq - last_seq);
    return delta >= 1U && delta <= 0x7FFFFFFFU;
}

static int HandleNv1Frame(Nv1Receiver *rx, const uint8_t frame[NV1_FRAME_BYTES],
                          uint64_t received_us, uint64_t mono_us)
{
    Nv1Command cmd;
    cmd.version = frame[2];
    cmd.valid = frame[3];
    cmd.sequence = ReadU32Le(frame + 4U);
    cmd.stamp_ns = ReadU64Le(frame + 8U);
    cmd.expires_ns = ReadU64Le(frame + 16U);
    cmd.vx = ReadFloatLe(frame + 24U);
    cmd.vy = ReadFloatLe(frame + 28U);

    /* 版本、valid 枚举和浮点有限性检查：非法帧立即撤销当前导航请求。 */
    if (cmd.version != NV1_VERSION || (cmd.valid != 0U && cmd.valid != 1U) ||
        !isfinite(cmd.vx) || !isfinite(cmd.vy)) {
        ++rx->nv_rejected;
        nv1_revoke_active(rx);
        return -1;
    }

    if (cmd.valid == 0U) {
        if (cmd.expires_ns != 0ULL || cmd.vx != 0.0f || cmd.vy != 0.0f) {
            ++rx->nv_rejected;
            nv1_revoke_active(rx);
            return -1;
        }
    } else {
        if (cmd.expires_ns <= cmd.stamp_ns ||
            (cmd.expires_ns - cmd.stamp_ns) > NV1_MAX_TTL_NS) {
            ++rx->nv_rejected;
            nv1_revoke_active(rx);
            return -1;
        }
        const float speed = hypotf(cmd.vx, cmd.vy);
        if (!isfinite(speed) || speed > NV1_MAX_SPEED_M_S) {
            ++rx->nv_rejected;
            nv1_revoke_active(rx);
            return -1;
        }
    }

    /* 序号回绕单调递增且时间戳严格递增；重复与乱序拒绝且不续期。 */
    if (rx->has_seq) {
        if (!SequenceIsNewer(cmd.sequence, rx->last_seq) ||
            cmd.stamp_ns <= rx->last_stamp_ns) {
            ++rx->nv_rejected;
            return -1;
        }
    }

    /* 过期帧也推进序号基线，防止重发同一帧获得新期限。 */
    rx->has_seq = true;
    rx->last_seq = cmd.sequence;
    rx->last_stamp_ns = cmd.stamp_ns;
    if (cmd.valid == 0U) {
        rx->last_valid_seq = cmd.sequence;
        ++rx->nv_frames;
        ++rx->nv_revoke_frames;
        nv1_revoke_active(rx);
        return 1;
    }

    /* 只使用发送端时间差，向下取整到微秒，不补偿排队耗时。 */
    const uint64_t ttl_us = (cmd.expires_ns - cmd.stamp_ns) / 1000ULL;
    const uint64_t deadline_us = received_us + ttl_us;
    if (received_us > mono_us || mono_us >= deadline_us) {
        ++rx->nv_rejected;
        nv1_revoke_active(rx);
        return -1;
    }
    rx->last_valid_seq = cmd.sequence;
    rx->active = true;
    rx->active_expires_ns = cmd.expires_ns;
    rx->active_local_deadline_us = deadline_us;
    rx->active_vx = cmd.vx;
    rx->active_vy = cmd.vy;
    ++rx->nv_frames;
    return 1;
}

int nv1_feed(Nv1Receiver *rx, uint8_t byte, uint64_t received_us, uint64_t mono_us,
             Nv1VisionHandler on_sp37)
{
    if (rx == NULL) return -1;
    if (rx->used >= sizeof(rx->buf)) {
        DropBytes(rx, 1U);
    }
    rx->received_us[rx->used] = received_us;
    rx->buf[rx->used++] = byte;

    bool saw_error = false;
    while (rx->used > 0U) {
        DrainNoisePrefix(rx);
        if (rx->used < 2U) return saw_error ? -1 : 0;

        if (rx->buf[0] == (uint8_t)'S' && rx->buf[1] == (uint8_t)'P') {
            if (rx->used < NV1_SP_FRAME_BYTES) return saw_error ? -1 : 0;
            if (!verify_CRC16_check_sum(rx->buf, NV1_SP_FRAME_BYTES)) {
                ++rx->sp_crc_errors;
                DropBytes(rx, 1U);
                saw_error = true;
                continue;
            }
            uint8_t sp_frame[NV1_SP_FRAME_BYTES];
            memcpy(sp_frame, rx->buf, NV1_SP_FRAME_BYTES);
            DropBytes(rx, NV1_SP_FRAME_BYTES);
            ++rx->sp_frames;
            if (on_sp37 != NULL) on_sp37(sp_frame);
            return 2;
        }

        if (rx->buf[0] == NV1_HEAD_0 && rx->buf[1] == NV1_HEAD_1) {
            if (rx->used < NV1_FRAME_BYTES) return saw_error ? -1 : 0;
            if (!verify_CRC16_check_sum(rx->buf, NV1_FRAME_BYTES)) {
                ++rx->nv_crc_errors;
                /* 交接约定：CRC 失败的 NV 必须立即撤销当前导航请求，并滑窗继续尝试消费后续完整帧。 */
                nv1_revoke_active(rx);
                DropBytes(rx, 1U);
                saw_error = true;
                continue;
            }
            uint8_t nv_frame[NV1_FRAME_BYTES];
            memcpy(nv_frame, rx->buf, NV1_FRAME_BYTES);
            const uint64_t end_us = rx->received_us[NV1_FRAME_BYTES - 1U];
            DropBytes(rx, NV1_FRAME_BYTES);
            return HandleNv1Frame(rx, nv_frame, end_us, mono_us);
        }

        DropBytes(rx, 1U);
    }
    return saw_error ? -1 : 0;
}

int nv1_velocity(Nv1Receiver *rx, uint64_t mono_us,
                 float *vx, float *vy)
{
    if (vx != NULL) *vx = 0.0f;
    if (vy != NULL) *vy = 0.0f;
    if (rx == NULL || !rx->active) return 0;

    if (mono_us >= rx->active_local_deadline_us) {
        nv1_revoke_active(rx);
        return 0;
    }

    if (vx != NULL) *vx = rx->active_vx;
    if (vy != NULL) *vy = rx->active_vy;
    return 1;
}

bool nv1_gimbal_to_base(float theta_rad, float vx_gimbal, float vy_gimbal,
                        float *vx_base, float *vy_base)
{
    if (vx_base != NULL) *vx_base = 0.0f;
    if (vy_base != NULL) *vy_base = 0.0f;
    if (vx_base == NULL || vy_base == NULL) return false;
    if (!isfinite(theta_rad) || !isfinite(vx_gimbal) || !isfinite(vy_gimbal))
        return false;

    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    const float bx = c * vx_gimbal - s * vy_gimbal;
    const float by = s * vx_gimbal + c * vy_gimbal;
    if (!isfinite(bx) || !isfinite(by)) return false;

    *vx_base = bx;
    *vy_base = by;
    return true;
}
