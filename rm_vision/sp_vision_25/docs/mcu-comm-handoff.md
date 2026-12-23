# RK3588 哨兵视觉与电控通信交接文档（`sp_vision_25`）

> [!IMPORTANT]
> **联调基线与实装确认（2026-11-29）**
> - **视觉基线**：分支 `feat/rm-detector`（`sp_vision_rk3588` 统一入口 + `configs/rk3588_sentry.yaml`）
> - **电控固件**：上板 `Gimbal-Vision-Debug`（`PC_LINK_ENABLE=1`，`d:\Project\up`）
> - **协议与符号对齐结论**：
>   1. 上行 `GimbalToVision` **43 字节**，下行 `VisionToGimbal` **37 字节**（新增 `mode = 3`、`big_yaw_yaw`、`big_yaw_pitch`）。
>   2. 电控上行 `q[wxyz]` 已完成 BMI088→小 Yaw 机械 FLU：`q_mech = q_solver * Rz(+90)`。物理安装：枪管 +X 前向，**小Yaw C板前方朝向 −X**（绕 Z 180°）。视觉 `R_gimbal2imubody = I`，禁止再乘 180°。
>   3. **Mode 1/2 `pitch`** 与 **Mode 3 `big_yaw_pitch`** 均为**下正上负**并直通；电控 `VISION_PITCH_SIGN=+1`。视觉保持原样不取反。
>   4. 电控内部 `IMU_TO_JOINT_SIGN=-1`（MIT 正速度抬头）；视觉无需改发送符号。

---

## 1. 硬件接口与串口配置

| 项目 | 规格 / 实测值 | 说明 |
| :--- | :--- | :--- |
| 通信方式 | USB CDC-ACM 虚拟串口 | `comm_type: "gimbal"` |
| USB 设备标识 | `VID = 0x0483`, `PID = 0x5740`, `Serial = 335831563439` | `STMicroelectronics STM32 Virtual ComPort`，接口 `00` |
| 上位机设备节点 | `/dev/gimbal`（软链接至 `/dev/ttyACM*`） | 由 [70-sp-vision-gimbal.rules](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/deploy/udev/70-sp-vision-gimbal.rules) 绑定 |
| 串口参数 | **921600 bps，8N1，无硬件/软件流控** | 配置项：[rk3588_sentry.yaml](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/configs/rk3588_sentry.yaml#L74-L75)（`com_port: "/dev/gimbal"`, `com_baudrate: 921600`） |
| 字节序与对齐 | **小端序（Little-Endian）**，`__attribute__((packed))` | 1 字节紧缩对齐，结构体成员间无填充字节 |
| 波特率兼容性 | USB CDC 无物理波特率限制 | 上位机打开串口时会通过 `SET_LINE_CODING` 下发 `921600`；电控 `CDC_Control_FS` 需正常响应而不卡死 |

---

## 2. 协议帧结构定义

### 2.1 上行帧：电控 -> 视觉（`GimbalToVision`，固定 43 字节，约 500 Hz）

对应源码：[gimbal.hpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/io/gimbal/gimbal.hpp#L18-L32)

| 字节偏移 | 长度 | 类型 | 字段名 | 单位 | 含义与约束 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0..1` | 2 B | `uint8_t[2]` | `head` | - | 固定帧头 `'S'`, `'P'`（`0x53, 0x50`） |
| `2` | 1 B | `uint8_t` | `mode` | - | 电控自瞄授权状态：`0`=未授权（`IDLE`），`1`=授权自瞄（`AUTO_AIM`，当前条件为**遥控器在线 && 左拨杆中位**）；`2/3` 保留给大小符 |
| `3..18` | 16 B | `float[4]` | `q[4]` | - | 小 Yaw 机械 FLU 姿态四元数，顺序 **`[w, x, y, z]`**（电控已完成安装旋转补偿，须为单位四元数且有限值） |
| `19..22` | 4 B | `float` | `yaw` | `rad` | 与 `q` 一致的云台机械 FLU ZYX 欧拉 `yaw` |
| `23..26` | 4 B | `float` | `yaw_vel` | `rad/s` | 同姿态观测的 `yaw` 角速度 |
| `27..30` | 4 B | `float` | `pitch` | `rad` | 与 `q` 一致的云台机械 FLU ZYX 欧拉 `pitch` |
| `31..34` | 4 B | `float` | `pitch_vel` | `rad/s` | 同姿态观测的 `pitch` 角速度 |
| `35..38` | 4 B | `float` | `bullet_speed` | `m/s` | 实时弹速；无裁判系统数据时电控默认填 **`24.0f`**。**严禁传 `0`、负数或 `NaN`**。另视觉 [planner.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/tasks/auto_aim/planner/planner.cpp#L30-L32) 对 `<10` 或 `>25 m/s` 会回退为 `22.0 m/s`（若赛场弹速超 25 m/s 需放宽视觉上限） |
| `39..40` | 2 B | `uint16_t` | `bullet_count` | 发 | 累计发弹计数（非负整数） |
| `41..42` | 2 B | `uint16_t` | `crc16` | - | 对前 41 字节（`[0..40]`）计算的 RM CRC16（小端存放） |

> [!WARNING]
> **启动握手与授权约束**：
> - 上位机 `io::Gimbal` 构造函数启动后会阻塞等待**第一帧有效的 43 字节 `GimbalToVision` 数据**，之后若连续 `>100 ms` 未收到有效上行帧会切回 `IDLE` 并尝试重连串口。因此电控上电后应以稳定频率持续发送 43 B 帧。
> - 视觉主环只有看到上行 `mode == 1` 时才运行自瞄/全向搜寻并下发 `mode = 1/2/3`；上行 `mode != 1` 时视觉强制下发全零安全帧 `mode = 0`。

### 2.2 下行帧：视觉 -> 电控（`VisionToGimbal`，固定 37 字节，约 100 Hz）

对应源码：[gimbal.hpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/io/gimbal/gimbal.hpp#L34-L50)、[gimbal.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/io/gimbal/gimbal.cpp#L27-L48)

| 字节偏移 | 长度 | 类型 | 字段名 | 单位 | 含义与生效条件 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0..1` | 2 B | `uint8_t[2]` | `head` | - | 固定帧头 `'S'`, `'P'`（`0x53, 0x50`） |
| `2` | 1 B | `uint8_t` | `mode` | - | 控制模式：<br>`0` = IDLE 不接管（回手动；空转/丢失/未授权）<br>`1` = AIM 主自瞄控制，**不开火**<br>`2` = AIM_FIRE 主自瞄控制，**且允许开火**<br>`3` = SEARCH 四路辅助搜寻 / 抢切引导（控制**大 Yaw 相对角** + 小 Yaw 回中，**不开火**） |
| `3..6` | 4 B | `float` | `yaw` | `rad` | 主自瞄世界系目标 `yaw`，**左正右负**（仅 `mode = 1/2` 有效，`mode = 0/3` 置 `0.0f`） |
| `7..10` | 4 B | `float` | `yaw_vel` | `rad/s` | 主自瞄目标 `yaw` 前馈角速度（仅 `mode = 1/2` 有效） |
| `11..14` | 4 B | `float` | `yaw_acc` | `rad/s²` | 主自瞄目标 `yaw` 前馈角加速度（仅 `mode = 1/2` 有效） |
| `15..18` | 4 B | `float` | `pitch` | `rad` | 主自瞄世界系目标 `pitch`，**下正上负**（仅 `mode = 1/2` 有效，`mode = 0/3` 置 `0.0f`） |
| `19..22` | 4 B | `float` | `pitch_vel` | `rad/s` | 主自瞄目标 `pitch` 前馈角速度（仅 `mode = 1/2` 有效） |
| `23..26` | 4 B | `float` | `pitch_acc` | `rad/s²` | 主自瞄目标 `pitch` 前馈角加速度（仅 `mode = 1/2` 有效） |
| `27..30` | 4 B | `float` | `big_yaw_yaw` | `rad` | 四路辅助**大 Yaw 当前朝向坐标系**下目标水平相对偏角，**左正右负**（仅 `mode = 3` 有效，`mode = 0/1/2` 置 `0.0f`） |
| `31..34` | 4 B | `float` | `big_yaw_pitch` | `rad` | 四路辅助大 Yaw 安装水平面下的俯仰角，**下正上负**（与 Mode 1/2 `pitch` 同号直通 `WorldPitch`；仅 `mode = 3` 有效） |
| `35..36` | 2 B | `uint16_t` | `crc16` | - | 对前 35 字节（`[0..34]`）计算的 RM CRC16（小端存放） |

> [!NOTE]
> 上位机 `sanitize_tx_packet()` 在发送前做有限值与范围检查：若任意浮点为 `NaN`/`Inf` 或 `mode > 3`，上位机强制改发 `mode = 0` 且全字段清零的安全帧。

### 2.3 电控端 C 语言结构体参考（STM32 / GCC）

```c
#pragma once
#include <stdint.h>

typedef struct __attribute__((packed))
{
  uint8_t  head[2];       // {'S', 'P'} -> {0x53, 0x50}
  uint8_t  mode;          // 0: 未授权 IDLE, 1: 授权自瞄 AUTO_AIM
  float    q[4];          // [w, x, y, z] 小 Yaw 机械 FLU
  float    yaw;           // rad
  float    yaw_vel;       // rad/s
  float    pitch;         // rad
  float    pitch_vel;     // rad/s
  float    bullet_speed;  // m/s (默认 24.0f, 禁止 <=0/NaN)
  uint16_t bullet_count;
  uint16_t crc16;         // CRC16 over bytes [0..40]
} GimbalToVision_t;

typedef struct __attribute__((packed))
{
  uint8_t  head[2];        // {'S', 'P'} -> {0x53, 0x50}
  uint8_t  mode;           // 0: 不控制, 1: 主自瞄不开火, 2: 主自瞄开火, 3: 四路辅助(大Yaw相对角)
  float    yaw;            // rad, 主自瞄世界系目标 yaw (左正右负)
  float    yaw_vel;        // rad/s
  float    yaw_acc;        // rad/s^2
  float    pitch;          // rad, 主自瞄世界系目标 pitch (下正上负)
  float    pitch_vel;      // rad/s
  float    pitch_acc;      // rad/s^2
  float    big_yaw_yaw;    // rad, 大Yaw坐标系相对目标yaw (左正右负)
  float    big_yaw_pitch;  // rad, 大Yaw坐标系目标pitch (下正上负，直通WorldPitch)
  uint16_t crc16;          // CRC16 over bytes [0..34]
} VisionToGimbal_t;

_Static_assert(sizeof(GimbalToVision_t) == 43, "GimbalToVision_t must be 43 bytes");
_Static_assert(sizeof(VisionToGimbal_t) == 37, "VisionToGimbal_t must be 37 bytes");
```

---

## 3. 坐标系、符号约定与当前视觉参数

### 3.1 坐标系与外参对齐

1. **FLU 右手坐标系**：`X` 前、`Y` 左、`Z` 上；ZYX 欧拉顺序 `yaw -> pitch -> roll`。
2. **`R_gimbal2imubody`（单位阵）**：电控在发送 `GimbalToVision.q[4]` 前已完成 BMI088 → 小 Yaw 机械 FLU 的安装旋转补偿，因此视觉 [rk3588_sentry.yaml](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/configs/rk3588_sentry.yaml#L19) 配置为 `R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]`（严禁双端重复旋转）。
3. **主相机相对炮管平移**：[rk3588_sentry.yaml](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/configs/rk3588_sentry.yaml#L23) 当前配置 `t_camera2gimbal: [0.13160669975045827, 0.060, 0.0326]` m（镜头位于炮管前 `0.1316 m`、左 `60 mm`、上 `32.6 mm`）。
4. **Yaw / Pitch 正方向（Mode 1/2 与 Mode 3 完全一致）**：
   - **`yaw` / `big_yaw_yaw`**：**左正右负**（目标在云台/大 Yaw 左侧为正）。注意：Mode 1/2 `yaw` 为世界系误差跟踪参考，电控使用 `DOUBLE_YAW_VISION_YAW_SIGN = +1` 做误差跟踪与下板航向对齐，勿当机械角直灌；Mode 3 `big_yaw_yaw` 为大 Yaw 相对误差角。
   - **`pitch` / `big_yaw_pitch`**：**下正上负**（目标高于水平线为负、低于水平线为正）。来源依据：[planner.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/tasks/auto_aim/planner/planner.cpp#L176)（`-bullet_traj.pitch - pitch_offset_`）与 [decider.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/tasks/omniperception/decider.cpp#L248-L250)（图像 `y` 向下为正 `atan2(y, hypot(1, x))`）。电控侧 Mode 1/2 与 Mode 3 均不取负号，直通 `WorldPitch` IMU 姿态外环（实测机械软限位约 `[-0.599, +0.492] rad`）。

### 3.2 Mode 3（四路辅助搜寻 / 抢切）语义与保持行为

对应源码：[sp_vision_rk3588.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/src/sp_vision_rk3588.cpp#L375-L390)、[search_holder.hpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/tasks/omniperception/search_holder.hpp#L126-L136)

1. **触发与退出**：仅在上行 `mode == 1` 且主相机处于 `switching`（抢切）或 `lost`（连续丢帧超过 `max_temp_lost_count`）时，若四路副相机存在有效期内的目标，视觉发送 `mode = 3`；主相机重新跟踪或取消授权后切回 `mode = 1/2` 或 `mode = 0`。
2. **四路相机大 Yaw 基准角**（见 [rk3588_sentry.yaml](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/configs/rk3588_sentry.yaml#L127-L225)）：
   - `video0`（`front_left`）：`+45.0°`（左前）
   - `video2`（`front_right`）：`-45.0°`（右前）
   - `video4`（`back_right`）：`-135.0°`（右后）
   - `video6`（`back_left`）：`+135.0°`（左后）
3. **防重复累加**：`SearchTargetHolder` 在丢帧保持期（`search_hold_time = 0.5 s`、`switch_hold_time = 1.5 s`）内会在主环每拍持续输出同一组锁存的 `(big_yaw_yaw, big_yaw_pitch)`。电控侧**仅在 `big_yaw_yaw` 相对角发生变化时**锁存 `big_target = heading + big_yaw_yaw`，并令小 Yaw 回中（`0`）。

### 3.3 当前视觉控制相关参数摘要（[rk3588_sentry.yaml](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/configs/rk3588_sentry.yaml#L47-L100)）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `max_temp_lost_count` | `26` | 主相机连续丢目标容忍帧数（约 `0.80 s @ 32.5 fps`），超限后才退入 `lost` 并允许 `mode = 3` |
| `fire_thresh` | `0.0035 rad`（约 `0.20°`） | TinyMPC 预测轨线与规划轨线误差小于该阈值时允许下发 `mode = 2` |
| `max_yaw_acc` / `max_pitch_acc` | `20.0` / `20.0 rad/s²` | TinyMPC 加速度约束初始试验值，需结合云台实机响应联调确认 |
| `search_hold_time` / `switch_hold_time` | `0.5 s` / `1.5 s` | Mode 3 丢目标搜寻 / 抢切相对角保持时长 |
| `search_max_age` / `search_refresh_angle_deg` | `0.3 s` / `60.0°` | 副相机最大帧龄 / 同级目标刷新角窗口 |

---

## 4. RM CRC16 校验算法与标准测试向量

### 4.1 校验代码（与上位机 `tools/crc.cpp` 完全一致）

- 参数：`Init = 0xFFFF`，反射查表多项式 `0x8408`（`CRC-16/MCRF4XX` / RM 标准 CRC16），校验范围不包含最后 2 字节 `crc16`，小端存储（低字节在前）。

```c
#include <stdbool.h>
#include <stdint.h>

static const uint16_t RM_CRC16_TABLE[256] = {
  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
  0x3de3, 0x2c6a, 0x1ef1, 0x0f78
};

uint16_t rm_get_crc16(const uint8_t * data, uint32_t len_without_crc)
{
  uint16_t crc = 0xffff;
  while (len_without_crc--) {
    crc = (crc >> 8) ^ RM_CRC16_TABLE[(crc ^ *data++) & 0x00ff];
  }
  return crc;
}

bool rm_check_crc16(const uint8_t * frame, uint32_t total_len)
{
  if (total_len < 3) return false;
  uint16_t rx_crc = ((uint16_t)frame[total_len - 1] << 8) | frame[total_len - 2];
  return rm_get_crc16(frame, total_len - 2) == rx_crc;
}
```

### 4.2 标准十六进制测试向量

1. **下行安全停止帧 `VisionToGimbal`（37B，`mode = 0`，全零）** — `crc16 = 0xb200`（小端：`00 b2`）
   ```text
   53 50 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 b2
   ```

2. **下行主自瞄帧 `VisionToGimbal`（37B，`mode = 1, yaw = 0.10f, yaw_vel = 0.20f, yaw_acc = 0.30f, pitch = -0.05f, 其余 0`）** — `crc16 = 0x79b1`（小端：`b1 79`）
   ```text
   53 50 01 cd cc cc 3d cd cc 4c 3e 9a 99 99 3e cd cc 4c bd 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 b1 79
   ```

3. **下行全向搜寻帧 `VisionToGimbal`（37B，`mode = 3, yaw..pitch_acc = 0.0f, big_yaw_yaw = 0.785398f (+45°), big_yaw_pitch = 0.05f`）** — `crc16 = 0x30c6`（小端：`c6 30`）
   ```text
   53 50 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 d8 0f 49 3f cd cc 4c 3d c6 30
   ```

4. **上行反馈帧 `GimbalToVision`（43B，`mode = 1, q = [1, 0, 0, 0], yaw = 0.25f, yaw_vel = 0.0f, pitch = -0.10f, pitch_vel = 0.0f, bullet_speed = 24.0f, bullet_count = 1`）** — `crc16 = 0x310b`（小端：`0b 31`）
   ```text
   53 50 01 00 00 80 3f 00 00 00 00 00 00 00 00 00 00 00 00 00 00 80 3e 00 00 00 00 cd cc cc bd 00 00 00 00 00 00 c0 41 01 00 0b 31
   ```

---

## 5. 通信频率、重连机制与安全契约

### 5.1 视觉侧重连与时间同步机制（[gimbal.cpp](file:///home/pi/Project/RoboMaster/rm_vision/sp_vision_25/io/gimbal/gimbal.cpp#L20-L26)）

- **读超时与断线重连**：读超时 `10 ms`；空读不记错误，**仅当发生 I/O 异常、连续 `>100 ms` 无有效帧、或连续 `10` 次 CRC16/非法四元数错误**时触发重连（立即将视觉内部 `mode_` 置 `IDLE`，最多重试 `10` 次，退避 `50 / 100 / 200 ms`）。
- **四元数插值对齐**：`q(t)` 保留最近 `1000` 帧滑窗，按图像时间戳做 `slerp` 插值，最多等待 `20 ms`。建议电控保持 **200 ~ 500 Hz** 稳定上行，且不要出现 `>100 ms` 的连续断流。

### 5.2 电控侧安全与 CDC 要求

- **环形缓冲流式寻帧**：禁止假定单次 USB 回调必为完整 37 B（防粘包/分片），按 `'S', 'P'` 对齐后校验长度 `37`、CRC16、`mode <= 3` 及全部浮点 `isfinite()`。
- **看门狗超时**：电控 `SP_VISION_TIMEOUT_MS = 200`，超 `200 ms` 无有效下行或收到 `mode = 0` 时立即退出视觉接管并停止发射。
- **STM32 USB CDC**：`CDC_Receive_FS` 拷贝完数据需重新使能 `USBD_CDC_ReceivePacket`；发送 `CDC_Transmit_FS` 忙时采用非阻塞丢拍/队列，不要阻塞中断；上位机未打开串口时允许出现少量 `tx_busy` 上涨，只要上行 `rx`/`frame` 持续增加且无 `>100 ms` 断流即可正常联调。

---

## 6. 联调命令与联合验收清单

### 6.1 上位机快速检查与纯串口测试命令

```bash
cd /home/pi/Project/RoboMaster/rm_vision/sp_vision_25

# 1. 确认设备与配置文件
ls -la /dev/gimbal /dev/ttyACM*
./build/rk3588-unified/sp_vision_rk3588 configs/rk3588_sentry.yaml --check-config

# 2. 纯串口 37B 对拍与符号验收（Mode 1：目标抬头 -0.15 rad）
./build/rk3588-unified/gimbal_dummy_comm_test configs/rk3588_sentry.yaml \
  --wait-rx --mode 1 --yaw 0 --yaw-vel 0 --yaw-acc 0 --pitch -0.15 --duration 3

# 3. 纯串口 Mode 3 符号验收（big_yaw_pitch = -0.15 rad，同样应抬头；大 Yaw 向左转 +45° 可设 --big-yaw-yaw 0.7854）
./build/rk3588-unified/gimbal_dummy_comm_test configs/rk3588_sentry.yaml \
  --wait-rx --mode 3 --big-yaw-yaw 0 --big-yaw-pitch -0.15 --duration 3

# 4. 启动完整视觉自瞄（主相机 + 四路 USB + TinyMPC + 串口）
./build/rk3588-unified/sp_vision_rk3588 configs/rk3588_sentry.yaml
```

### 6.2 双方联调签核清单

- [ ] **链路与 CRC**：电控上行 43 B 连续（≥200 Hz，无 `>100 ms` 断流），视觉不再卡 `Waiting for first valid q`；电控 RTT `[vision] online=1` 且 `crc`/`invalid` 不上涨。
- [ ] **授权切换**：左拨杆中位时视觉打印 `[Gimbal] Switch to AUTO_AIM`，离中位立即下发 `mode = 0`。
- [ ] **IMU 坐标系一致性**：`R_gimbal2imubody = I`；静止水平时目标在相机前方水平高度与枪口指向一致，逆时针左转云台 `q` 解算 yaw 增大、低头 pitch 增大。
- [ ] **Mode 1/2 与 Mode 3 同号 Pitch 验收**：分别发 `--mode 1 --pitch -0.15` 与 `--mode 3 --big-yaw-pitch -0.15`，两条均**抬头**。
- [ ] **Mode 3 大 Yaw 相对角防飞转**：遮挡主相机、仅侧/后副相机见目标，大 Yaw 向目标方向旋转且小 Yaw 回中；`0.5s` 保持期间大 Yaw 不重复累加转飞，目标进入主相机后切回 `mode = 1/2`。
- [ ] **弹速与开火**：无裁判数据时上行 `bullet_speed = 24.0f`；仅 `mode = 2` 且满足电控自身允许条件时发射，丢失或退控立即停火。
