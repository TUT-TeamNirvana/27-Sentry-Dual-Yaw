# 实验性串口协议 v2

该协议由本次实现定义，**与原 rm_serial_driver 的 0xA5/0x5A packed struct 不兼容**。原固件未修改，必须先让下位机实现并联调本协议。多相机 launch 只启动 vision_serial_v2，不同时启动原串口驱动。

所有多字节整数和 IEEE754 float32 均为 little endian；无 C 位域和隐式 padding。

| 偏移 | 类型 | 内容 |
|---|---|---|
| 0 | uint8[2] | magic：0x52 0x56（RV） |
| 2 | uint8 | version：2 |
| 3 | uint8 | kind：1 命令，2 反馈 |
| 4 | uint8 | mode：1 SEARCH，2 TRACKING |
| 5 | uint8 | valid：仅允许 0 或 1 |
| 6 | uint32 | 命令序号；反馈回显已接受序号 |
| 10 | uint16 | payload 字节数，最大 46 |
| 12 | byte[N] | payload |
| 12+N | uint16 | CRC16，覆盖头和 payload |

CRC 为 CRC-16/CCITT-FALSE：poly=0x1021，init=0xFFFF，refin=false，refout=false，xorout=0。`123456789` 校验值为 0x29B1。它与原驱动的 CRC 实现不应混用。

## 命令

- `valid=0`：payload 长度必须为 0。下位机立即清除旧的搜索/跟踪命令有效性，不能继续执行旧目标角度或开火。机械保持/刹车行为需由固件方明确。
- `SEARCH + valid=1`：8 字节，`float yaw_base, pitch_base`。yaw 相对底盘前方，左转为正，绕回到 [-pi,pi]；pitch 水平为零、抬头为正，范围 [-pi/2,pi/2]。考虑 float32 边界舍入。固件负责角度限位及从底盘相对角转换到执行器坐标。
- `TRACKING + valid=1`：46 字节：`uint8 id, armors_num`，接着 11 个 float：`x,y,z,yaw,vx,vy,vz,v_yaw,r1,r2,dz`。位置和速度在 odom 中，米、米/秒；yaw 是敌方目标模型朝向，rad；v_yaw 为 rad/s。其余字段保留原主跟踪器语义。
- ID：outpost=0、1–5 对应 1–5、guard=6、base=7。armors_num 允许 2/3/4。

序号由管理器逐周期递增，uint32 绕回。串口节点会重发最新命令；本地命令超过 0.1 s（ROS 时间与单调接收时间均检查）后只发送同序号的 invalid 命令。固件应允许同序号重发和有效性撤销，不将序号作为跨重启的身份凭据。当前没有启动握手或防重放协议。

## 反馈

kind=2，mode 是已接受模式，valid 是当前已接受命令有效性，sequence 是已接受命令序号。22 字节 payload：

`uint8 detect_color, reset_tracker; float yaw_base, pitch_base, odom_roll, odom_pitch, odom_yaw`。

- detect_color：0 红、1 蓝；reset_tracker：0/1，上升沿触发复位。
- yaw_base、pitch_base 是云台相对底盘的实际编码器角度，符号同 SEARCH，不能回显设定值冒充实测。
- odom 三个角度为原主相机链路使用的 ROS RPY 姿态，rad；与底盘相对编码器角度分开。
- 串口仅发布与近 0.1 s 内实际发送命令的序号、模式、valid 一致的反馈；重复发送同一序号不会延长该 ACK 的新鲜窗口。真机反馈需要周期发送；管理器超过 0.2 s 未收到反馈时不发送有效命令。模拟器只模拟协议和即时编码器跟随，不能代表云台动力学。

建议下位机以 0.2 s 命令看门狗撤销 valid，具体值需固件联调。CRC 错误、未知版本/模式、非法载荷不应刷新看门狗。测试模拟器实现了这些长度/CRC校验和超时撤销，但不是固件实现。

## TF 约定

v2 串口节点发布 `odom -> base_link -> gimbal_link`。base_link 是以云台旋转中心为原点的底盘方向参考；暂不包含底盘里程计平移。利用 odom 云台姿态和底盘相对编码器姿态解算底盘旋转，不把 odom 云台 yaw 当底盘 yaw。

ROS 的正 pitch 使前方 x 轴朝下，因此 `base_link -> gimbal_link` 使用 RPY(0,-pitch_base,yaw_base)。主相机固定外参继续由上游 gimbal description 提供，必须按实际安装修改。若系统已有同名 base_link 或 odom TF 发布者，需先统一帧和发布职责，不能同时广播冲突 TF。
