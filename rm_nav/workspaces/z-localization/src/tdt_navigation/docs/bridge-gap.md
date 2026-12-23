# NV1 云台系速度与 SP 共用串口

当前默认 preview，两个 navigation_socket 为空。电控交接文档位于 rm_vision/sp_vision_25/docs/mcu-navigation-handoff.md。电控 `super-cap-mix` 已更新至 `98aa453`（独立克隆 `mpc-world-yaw-control`），其中 `71ea039` 改为按 USB 帧尾接收微秒时间判定 TTL；低速串口台架已确认 `+X`、`+Y`、大 Yaw 逆时针约 `100°` 变换、撤销与 100 ms 硬断流停转。

## 部署条件

1. 电控确认 NV1 v1 输入为雷达随动云台系、相对角符号和接管策略已验收后，site.yaml 才可标记 bridge.protocol_approved 为 true，并严格按固件类型配对：旧对时固件填 `NV1` + `host_unix_ns`，`71ea039`+ 收包计时固件填 `NV1_RX_TTL` + `mcu_rx_mono_us`（禁止混配）。保留主机与雷达时间验证、发送前过期检查、地图等原有检查。
2. 同机同用户启动，视觉 configs/rk3588_sentry.yaml 和导航 config/runtime.yaml 设置相同 navigation_socket，例如 rm.sentry.nv1，不含 @。先启动视觉并确认 SP 反馈，再以 deployment、use_sim_time=false、output 为 nv1 启动 navigation.launch.py。视觉进程重启后导航需重新连接，重启导航进程即可。关闭时恢复 preview 并清空套接字名，重启两端。
3. 导航每 20 ms 提交本机数据报，串口实际发送由有效 SP 反馈触发。command_preview 仅用于诊断。桥接就绪只代表本机提交成功。真实收包、控制权和执行结果须由电控核实。

## 通信边界

云台偏航 ψ 与速度来自同一定位版本。vx = cosψ vx_map + sinψ vy_map，vy = −sinψ vx_map + cosψ vy_map。导航提交 32 字节载荷，含 32 位序号、Unix 纳秒生成时间和截止时间、云台系 vx 和 vy（m/s）。视觉独占串口，检查时间并追加 CRC16，发送 34 字节 NV1。有效期从生成时刻算起，最长 100 ms。导航重启后须由电控在隔离状态确认新会话并重置接收状态。

发送和接收使用非阻塞 Unix 数据报，接收端同 UID 校验，单轮最多读取 16 次，过载丢弃本批，正常仅取最新值。串口写超时 10 ms，锁竞争及视觉并载抖动待测。禁止以回放或离线场地驱动底盘。

交叉测试用真实固件 pc_usb_link.c、nv1_protocol.c、sp_vision_protocol.c 和 CRC8_CRC16.c，仅替代硬件外设及系统时钟。该测试不执行底盘控制。
## 从 RoboMaster 根目录复测

```bash
(
  cd rm_vision/sp_vision_25 &&
  cmake --build build/rk3588-unified --target sp_vision_rk3588 -j2 &&
  bash tests/run_nv1.sh
)
(
  cd rm_nav/workspaces/z-localization &&
  source install/setup.bash &&
  cmake --build build/tdt_navigation --target navigation_node -j2 &&
  ctest --test-dir build/tdt_navigation --output-on-failure
)
```
