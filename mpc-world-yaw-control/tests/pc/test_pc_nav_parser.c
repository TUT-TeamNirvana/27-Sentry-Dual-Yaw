/* MiniPC 0xA6 导航包解析单元测试（独立新建）。
 * 覆盖仓库已文档化的 LIF 扩展导航帧（pc_vision DecodeNav），不改 USB 接线：
 *   1. 完整帧：version=1、sequence、vx/vy/wz、enabled、CRC16；
 *   2. 半包粘包：分片喂入与双帧背靠背；
 *   3. 噪声/CRC 错误后重新同步；
 *   4. NaN/Inf 与粗范围 |vx/vy|>10、|wz|>20 拒绝；
 *   5. enabled=0 清零速度且 PcNavigationRead 返回无效；
 *   6. 断流超时（PC_NAV_TIMEOUT_MS）后快照失效；
 *   7. 重复/逆序序号不延长有效期；超时后全零 disabled 包可重建序号基线。
 *
 * 已知缺口（本测试不接线）：当前运行固件 USB 只喂 SpVisionParser（'S''P'），
 * PcParser/0xA6 尚未挂入 pc_usb_link；线上坐标系 G 系 vs 大Yaw系、以及 G→B 执行
 * 接入 UpdateRemoteNavigation 仍待协议确认，不在此猜测实现。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "pc_vision.h"

static void Write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void WriteFloat(uint8_t *p, float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    p[0] = (uint8_t)bits;
    p[1] = (uint8_t)(bits >> 8);
    p[2] = (uint8_t)(bits >> 16);
    p[3] = (uint8_t)(bits >> 24);
}

static void EncodeNav(uint8_t out[PC_NAV_BYTES], uint16_t seq, float vx, float vy,
                      float wz, uint8_t enabled)
{
    memset(out, 0, PC_NAV_BYTES);
    out[0] = 0xA6;
    out[1] = 1U;
    Write16(out + 2, seq);
    WriteFloat(out + 4, vx);
    WriteFloat(out + 8, vy);
    WriteFloat(out + 12, wz);
    out[16] = enabled;
    out[17] = 0U;
    append_CRC16_check_sum(out, PC_NAV_BYTES);
}

int main(void)
{
    PcParser parser;
    PcNavigation nav;
    uint8_t frame[PC_NAV_BYTES];

    PcParserInit(&parser);
    EncodeNav(frame, 1U, 1.25f, -0.50f, 0.75f, 1U);

    /* 1+2. 噪声 + 半包粘包 */
    const uint8_t noise[] = {0x00, 0x11, 0x22, 0x7F}; /* 不含 0xA5/0xA6，避免误开长帧 */
    PcParserFeed(&parser, noise, sizeof(noise), 10U);
    PcParserFeed(&parser, frame, 7U, 20U);
    assert(!PcNavigationRead(&parser, 20U, &nav));
    PcParserFeed(&parser, frame + 7U, PC_NAV_BYTES - 7U, 20U);
    assert(PcNavigationRead(&parser, 20U, &nav));
    assert(nav.sequence == 1U && nav.enabled);
    assert(fabsf(nav.vx - 1.25f) < 1e-6f);
    assert(fabsf(nav.vy + 0.50f) < 1e-6f);
    assert(fabsf(nav.wz - 0.75f) < 1e-6f);
    assert(parser.nav_count == 1U);

    /* 双帧背靠背：seq=2 覆盖 */
    uint8_t joined[2U * PC_NAV_BYTES];
    EncodeNav(joined, 2U, 0.10f, 0.20f, 0.30f, 1U);
    EncodeNav(joined + PC_NAV_BYTES, 3U, -1.0f, 2.0f, -0.5f, 1U);
    PcParserFeed(&parser, joined, sizeof(joined), 30U);
    assert(PcNavigationRead(&parser, 30U, &nav));
    assert(nav.sequence == 3U);
    assert(fabsf(nav.vx + 1.0f) < 1e-6f);
    assert(parser.nav_count == 3U);

    /* 3. CRC 损坏不延长有效快照 */
    uint8_t corrupt[PC_NAV_BYTES];
    EncodeNav(corrupt, 4U, 3.0f, 0.0f, 0.0f, 1U);
    corrupt[5] ^= 0xFFU;
    const uint32_t accepted = parser.nav_count;
    const uint32_t crc_before = parser.crc_errors;
    PcParserFeed(&parser, corrupt, sizeof(corrupt), 40U);
    assert(parser.nav_count == accepted);
    assert(parser.crc_errors > crc_before);
    assert(PcNavigationRead(&parser, 40U, &nav));
    assert(nav.sequence == 3U);

    /* 4. NaN / Inf / 超范围拒绝 */
    uint8_t bad[PC_NAV_BYTES];
    const float nan_v = NAN;
    const float inf_v = INFINITY;
    uint32_t invalid_before = parser.invalid_frames;

    EncodeNav(bad, 4U, 0.0f, 0.0f, 0.0f, 1U);
    memcpy(bad + 4, &nan_v, sizeof(nan_v));
    append_CRC16_check_sum(bad, PC_NAV_BYTES);
    PcParserFeed(&parser, bad, sizeof(bad), 50U);
    assert(parser.invalid_frames == invalid_before + 1U);

    EncodeNav(bad, 4U, 0.0f, 0.0f, 0.0f, 1U);
    memcpy(bad + 8, &inf_v, sizeof(inf_v));
    append_CRC16_check_sum(bad, PC_NAV_BYTES);
    PcParserFeed(&parser, bad, sizeof(bad), 51U);
    assert(parser.invalid_frames == invalid_before + 2U);

    EncodeNav(bad, 4U, 10.1f, 0.0f, 0.0f, 1U);
    PcParserFeed(&parser, bad, sizeof(bad), 52U);
    assert(parser.invalid_frames == invalid_before + 3U);

    EncodeNav(bad, 4U, 0.0f, 0.0f, 20.1f, 1U);
    PcParserFeed(&parser, bad, sizeof(bad), 53U);
    assert(parser.invalid_frames == invalid_before + 4U);
    /* DecodeNav 校验失败时会把缓存 nav.enabled 清 false：非法帧立即撤销有效导航。 */
    assert(!PcNavigationRead(&parser, 53U, &nav));

    /* 恢复一条有效导航，再测 enabled=0 */
    EncodeNav(frame, 4U, 0.4f, -0.2f, 0.1f, 1U);
    PcParserFeed(&parser, frame, sizeof(frame), 55U);
    assert(PcNavigationRead(&parser, 55U, &nav));
    assert(nav.sequence == 4U);

    /* 5. enabled=0：解析接受但 Read 无效，速度清零 */
    EncodeNav(frame, 5U, 9.0f, 9.0f, 1.0f, 0U);
    PcParserFeed(&parser, frame, sizeof(frame), 60U);
    assert(parser.nav_count >= accepted + 2U);
    assert(parser.nav.sequence == 5U);
    assert(!parser.nav.enabled);
    assert(parser.nav.vx == 0.0f && parser.nav.vy == 0.0f && parser.nav.wz == 0.0f);
    assert(!PcNavigationRead(&parser, 60U, &nav));

    /* 重新使能 */
    EncodeNav(frame, 6U, 0.5f, -0.25f, 0.125f, 1U);
    PcParserFeed(&parser, frame, sizeof(frame), 70U);
    assert(PcNavigationRead(&parser, 70U, &nav));
    assert(nav.sequence == 6U && fabsf(nav.vx - 0.5f) < 1e-6f);

    /* 6. 断流超时 → Read 失效（消费侧视为指令清零） */
    assert(!PcNavigationRead(&parser, 70U + PC_NAV_TIMEOUT_MS, &nav));
    assert(nav.vx == 0.0f && nav.vy == 0.0f && nav.wz == 0.0f && !nav.enabled);

    /* 7. 重复序号拒绝；超时后全零 disabled 重建基线，再发新序号 */
    EncodeNav(frame, 6U, 1.0f, 0.0f, 0.0f, 1U);
    const uint32_t count_before_dup = parser.nav_count;
    PcParserFeed(&parser, frame, sizeof(frame), 200U);
    assert(parser.nav_count == count_before_dup); /* 仍在旧基线，重复 seq 拒绝 */

    EncodeNav(frame, 0U, 0.0f, 0.0f, 0.0f, 0U);
    PcParserFeed(&parser, frame, sizeof(frame), 200U + PC_NAV_TIMEOUT_MS);
    assert(parser.nav.sequence == 0U && !parser.nav.enabled);
    assert(!PcNavigationRead(&parser, 200U + PC_NAV_TIMEOUT_MS, &nav));

    EncodeNav(frame, 1U, 0.2f, 0.3f, 0.0f, 1U);
    PcParserFeed(&parser, frame, sizeof(frame), 400U);
    assert(PcNavigationRead(&parser, 400U, &nav));
    assert(nav.sequence == 1U && fabsf(nav.vx - 0.2f) < 1e-6f);

    /* 残片断流：超时后旧半包不得与新帧拼接 */
    PcParserInit(&parser);
    EncodeNav(frame, 1U, 1.0f, 0.0f, 0.0f, 1U);
    PcParserFeed(&parser, frame, 10U, 10U);
    EncodeNav(frame, 2U, 2.0f, 0.0f, 0.0f, 1U);
    PcParserFeed(&parser, frame, PC_NAV_BYTES, 10U + PC_TARGET_TIMEOUT_MS);
    assert(PcNavigationRead(&parser, 10U + PC_TARGET_TIMEOUT_MS, &nav));
    assert(nav.sequence == 2U && fabsf(nav.vx - 2.0f) < 1e-6f);

    puts("PASS pc_nav 0xA6: split/CRC/NaN/clamp/disable/timeout/seq-reset");
    return 0;
}