> 当前已按用户要求恢复为仅四轮速度PID，操作以[仅速度环调试基线](仅速度环调试基线.md)为准。下方外环、前馈、小陀螺及平滑说明属于此前版本，当前未启用。

# SWD无线烧录器与PID日志

## 已检查的连接

2026-10-31，电脑识别到Horco CMSIS-DAP v2（VID:PID=FAED:4873），OpenOCD成功通过SWD访问Cortex-M4，并在当时运行固件的0x2000A488找到SEGGER RTT控制块。该地址会随固件改变，启动脚本会重新搜索SRAM，不固定旧地址。本次连接检查未烧录、复位、halt或resume电机程序。

烧录器虽然还枚举出COM13，但当前只接SWD，不能将这个COM口当成已接好的UART链路。实际方案是：底盘任务写RTT内存环形缓冲 → 烧录器通过SWD读取 → OpenOCD RTT TCP端口9091 → Python上位机曲线与CSV。

## 使用步骤

1. 编译并烧录本次更新的`build/Debug/StandardRobotpp_master.hex`（或对应ELF）。代码不会自动发送运动命令；是否运动仍由DBUS使能与遥控决定。
2. 确认固件独立运行；关闭占用烧录器的IDE调试会话。以下命令均在工程根目录执行。
3. 第一个PowerShell终端启动RTT桥接并保持窗口运行：

```powershell
powershell -ExecutionPolicy Bypass -File .\start_pid_rtt.ps1
```

脚本通过`openocd_dap.cfg`连接，SWD时钟1000kHz，上行通道1映射到TCP9091。只连接，不烧录或复位；若固件被断点暂停，需要先让它正常运行。正确固件的`rtt channels`应列出`1: chassis_pid_v1 8192 0`。

Windows PowerShell 5.1兼容性：启动脚本保持ASCII文本，包含`SEGGER RTT`标识符的Tcl命令放在`openocd_pid_rtt.cfg`，避免向原生OpenOCD传递嵌套引号导致`Unexpected command line argument: RTT`。已用真实Windows PowerShell 5.1调用OpenOCD验证连接及9091端口收数；测试结束后关闭测试启动的进程，不占用烧录器。脚本修复不需要重新烧录固件。

4. 第二个终端启动上位机，默认显示ID1，但CSV会记录四轮：

```powershell
python tools/pid_rtt.py --plot --wheel 1 --duration 60 --output logs/first.csv
```

上图：红色为目标转子rpm，紫色为实际转子rpm；下图：绿色为电流指令，橙色为前馈（均C620原始值）。横轴使用开发板时间，避免无线批量到达造成图形时间畸变。窗口或Ctrl+C可提前结束；`--duration 0`表示持续记录。已有CSV不会被覆盖。

不需要图形时：

```powershell
python tools/pid_rtt.py --duration 60 --output logs/first.csv
```

5. 先架空确认四轮方向及日志正常，再在合适场地记录实际负载下的跟踪。初次用S2上位普通模式，完成S1停位→上位、回中解锁。分别小幅前进保持2～3秒、松杆待停、后退保持、松杆；避免一开始满速小陀螺。手动控制，记录期间不加断点。
6. 记录后可查看统计，并把CSV交给我分析：

```powershell
python tools/pid_rtt.py --analyze logs/first.csv --wheel 1
```

统计包括PID参数、平均/绝对/RMS转速误差和限幅比例，包含加减速过程，不自动将这些数字转换成新PID。需要结合目标/反馈曲线区分斜坡滞后、速度环滞后、稳态误差及振荡。每组参数使用不同CSV；一次只改一个参数，保留同一测试动作方便比较。

## 采集内容和单位

- `t_ms`：设备毫秒；`sequence`：采样序号；`device_dropped`：固件累计丢帧；`pc_elapsed_s`：接收端时间。
- `device_elapsed_s`：处理毫秒回绕后的设备相对时间；`capture_epoch`：捕获期间检测到的设备序号重启次数。
- `armed/mode/stop_reason/limited`：是否解锁、模式、停机原因、是否有轮速或电流限幅。
- `vx_ref_mps/vy_ref_mps/wz_command_rad_s`：车体平滑后、四轮统一限速前的目标；不是实测XY速度。
- `yaw_requested_rad_s/yaw_measured_rad_s`：角速度外环的给定与IMU反馈。
- `w1_...`到`w4_...`：转子目标、原始反馈、低通后反馈（rad/s），电流指令、P/I/D/前馈输出（原始值），本次实际使用的Kp/Ki/Kd。

日志记录真实原始转子方向，某些轮子正常前进时转速为负。`current_raw`是发送给电调的电流指令，不是实测电流；原始转速反馈即使停机仍会记录，可用于观察滑行。失联状态下缓存反馈可能过期，需同时看`armed/stop_reason`。

## 性能和排查

独立上行通道1，通道0原日志保持。每20ms采样一次（50Hz），284字节/帧（v2），约14.2kB/s；8KiB环形缓冲为非阻塞整帧跳过模式。底盘任务只复制数据和计算CRC32，不做浮点printf、串口等待、TCP或文件写入。上位机未连接、无线延迟或带宽不足时丢弃日志，不等待，不自动改变电机输出。

固件`chassis_telemetry_debug`可查看sent、dropped、sequence、init_failed。上位机显示missing、bad_crc、resets。若掉帧明显，先检查连接或把`CHASSIS_TELEMETRY_PERIOD_MS`由20改为40/50后重编译；数据质量不足时不应仅凭曲线调PID。50Hz适合初步观察慢速跟踪，不能可靠判断25Hz以上的振荡；提高采样频率前先确认SWD无线带宽能承受。

没有PID1帧时，依次确认新固件已烧录、任务在运行、RTT通道1已创建、OpenOCD脚本与Python均为9091端口、烧录器未被其他调试器占用。SWD设备已被识别不代表新遥测固件已经部署。

## 验证边界

连接探测已在现有硬件上成功。新增协议通过实际C序列化与Python解码的交叉测试，覆盖CRC、TCP分段/错位恢复、丢帧、计时回绕和CSV接收；模拟RTT缓冲已满时底盘仍维持解锁并继续控制。代码及脚本已准备好，但未自动烧录、启动电机或收集新的带运动实测日志，因此本轮不预先声称PID已经调优。

`tests/chassis/run_tests.ps1`包括C控制回归和Python协议/TCP/CSV测试。`-O2`、`-Os`均通过，Tk实时曲线已用解码帧验证绘制；ARM Debug/Release构建通过并更新ELF/HEX/BIN。Debug RAM78600B、FLASH181860B，Release RAM78304B、FLASH97220B。修改前Git快照：`4a116e2`。


## 车体角速度与航向外环（v2）

这两个环控制车体旋转，不是独立云台电机或四轮角度环。CSV始终记录四轮与两个外环全部数据；`--view`只选择显示/分析哪个环。协议v2共284字节，Python仍可读取v1轮速固件，旧固件缺少的外环字段填NaN。

先停止底盘，关闭RTT进程并烧录本次 `cmake-build-debug/StandardRobotpp_master.elf`（同目录HEX已生成）。烧录后启动第一终端：

```powershell
cd "D:\Users\Echo\Desktop\Study\RoboMaster\Study\study_code\StandardRobotpp-master"
.\start_pid_rtt.ps1
```

保持第一终端运行，在第二终端进入同一目录后执行（一次只运行一个采集器，不能让两个TCP客户端争抢同一RTT通道）：

```powershell
python .\tools\pid_rtt.py --plot --view yaw --duration 60 --output logs/yaw_first.csv
# 或查看航向保持；每次使用新文件名
python .\tools\pid_rtt.py --plot --view heading --duration 60 --output logs/heading_first.csv
# 同一CSV可分别分析两个环
python .\tools\pid_rtt.py --analyze logs/yaw_first.csv --view yaw
python .\tools\pid_rtt.py --analyze logs/yaw_first.csv --view heading
```

角速度视图：上图红色目标/紫色IMU反馈（rad/s），下图绿色最终PI修正/橙色积分项（rad/s）。不是电流。
航向视图：上图红色目标/紫色实际朝向（度），下图绿色航向P环输出（rad/s，平滑之前）。目标按最短角误差对齐到实际角附近，避免跨±π显示虚假整圈误差。仅在`heading_hold=1`且IMU有效时显示航向对比，主动转向和小陀螺时无固定朝向目标。

新字段包含`heading_target_rad/heading_actual_rad/heading_error_rad`、`yaw_correction_rad_s/yaw_integral_rad_s`、`heading_hold/imu_ready/yaw_enabled`、`yaw_kp/yaw_ki/yaw_correction_max_rad_s/heading_kp/heading_rate_max_rad_s/heading_rate_rad_s/yaw_limited`。航向原始目标在保持关闭时可能是旧值，不能用于误差计算。`yaw_limited`是整个控制链的轮速/电流限幅标志，PI自身修正限幅还应比较`yaw_correction_rad_s`与上限。

采集建议：落地带负载，先静止几秒，再低速直行、短暂转向、松开转向并保持；先不测试高速小陀螺。有持续振荡或啸叫立即停机，不为凑满60秒继续运行。新日志用于先确认轮速跟踪，再判断角速度PI、最后判断航向P；不依据单个RMSE数值自动增大增益。当前保留用户参数：轮速235/.01/.1，角速度.3/.1，航向P3，纠偏上限1rad/s、航向输出上限1.6rad/s。本轮仅增加观测，没有在线参数写入。

本次验证：真实C帧→Python解码、v1/v2混合和坏帧恢复、TCP/CSV、外环分析及三种隐藏Tk绘图通过；ARM CLion Debug构建通过。未自动烧录或驱动电机，物理效果待新日志验证。
