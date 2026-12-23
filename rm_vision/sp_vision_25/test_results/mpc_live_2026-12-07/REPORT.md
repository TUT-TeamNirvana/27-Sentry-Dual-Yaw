# 同济 MPC 在线调参准备，2026-12-07

状态：实机上行验证完成；自动跟随和调参尚未执行。未修改任何生产代码或MPC配置。

## 实测

- /dev/gimbal -> ttyACM0，921600；采集5.0547秒，2497个CRC有效43字节上行帧，CRC重同步错误0。
- 数据记录为rx_baseline.bin、rx_baseline.jsonl、rx_summary.json。使用同仓库CRC16算法的逐位等价计算，时间戳为主机读取时刻，并非MCU采样时刻。
- 上行始终mode=0（空闲），反馈yaw/pitch、角速度、弹速24 m/s可读取。没有发送实机控制命令，没有跟踪误差/延迟/饱和的实测结论。
- 当前配置快照baseline.yaml：yaw/pitch加速度40/80 rad/s²，Q=[3e6,0]，R=[1]，控制频率200Hz。它与此前20/20初始配置不同，本轮未覆盖用户改动。
- 当前X0只有LightDM登录界面，没有已登录图形桌面。用pi旧Xauthority启动PlotJuggler被X11拒绝，日志保留。未修改X服务器访问控制，未在登录界面上启动root GUI。

## 最小测试程序修改

只修改tests/planner_test.cpp：始终发送不开火指令；仅在AUTO_AIM模式下控制；允许配置最长600秒的运行时长及必填JSONL路径；记录上行模式、实际控制标志与规划输出；反馈线程停止时退出；正常退出发送停止帧。未改生产接口、通信协议、算法或启动顺序。

原工具使用合成装甲板目标，不使用实时相机检测。不能将其调参结果直接声称为相机端到端跟踪通过。

JSONL为程序约100Hz采样的最新GimbalState，无MCU序号及采样时间戳，重复状态/host延迟无法完全分离。记录是缓冲文件输出，最长600秒，保留原有UDP JSON通道；未增加线程或队列。

## 验证边界

- Build passed：cmake --build build/rk3588-unified --target planner_test -j4，build.log。
- 隔离伪串口测试：python3 test_results/mpc_live_2026-12-07/check_no_fire.py。两组输入mode=0/1，各50条记录和51个有效下行帧；分别仅发送mode=0、mode=0/1，均无mode=2，最后停止帧mode=0，exit=0。结果no_fire_verification.json。
- 此测试调用真实Planner及Gimbal，伪串口仅模拟外部MCU，不访问实际电机。它不验证物理运动、实际下位机解析或电机安全限幅。
- git diff --check -- tests/planner_test.cpp 通过。
- 未调整Q/R、加速度或延迟参数：缺少自动模式实机跟踪证据。

## 显示依赖

官方ARM64 ros-humble-plotjuggler 3.17.2下载并解压到build/plotjuggler-local；另本地解压libqt5x11extras5、liblua5.1-0、libqt5websockets5。没有apt系统安装。--help实际运行成功；图形窗口尚未成功显示。

mpc_live_layout.xml由仓库mpc_layout.xml复制，曲线名称对应实际planner_test输出（plan/gimbal yaw、pitch及角速度/加速度），不会更改原布局。

登录桌面后，从项目根目录运行：

```bash
python3 test_results/mpc_live_2026-12-07/start_plotjuggler.py
```

UDP Server选JSON，端口9870。确认下位机自瞄mode=1、射击关闭后，才执行短时合成目标实验（此命令尚未在实机执行）：

```bash
./build/rk3588-unified/planner_test test_results/mpc_live_2026-12-07/baseline.yaml --w=0.5 --duration=30 --output=test_results/mpc_live_2026-12-07/follow_baseline.jsonl
```

实验会以世界坐标目标引导云台，合成目标不以当前云台姿态为中心。必须先确认实际朝向与运动范围，不可当作小幅零点相对激励。每次修改一个参数，用相同轨迹、采样与统计边界比较角度/角速度误差及规划饱和率；缺少转矩/电流上行时不能宣称测到电机转矩饱和。

## 当前需现场完成

登录用户图形桌面（或确定远程显示地址），并由电控切到AUTO_AIM。上行空闲模式及登录界面不能用于证明跟随有效，不能绕过模式检查或编造调参改善。
