# 整车旋转角速度外环（2026-11-01）

修改前提交c7ebe51；备份分支backup/before-yaw-rate-20261101。

当前试调：2026-11-01首轮日志后仅将Ki从0.002改为0.004（每10ms），P=0.20/D=0和所有限幅不变；下面参数表保留首次初值。

## 控制结构

遥控Wz -> 与底盘IMU Z角速度比较 -> 10ms PI纠偏 -> 原Wz+纠偏 -> 四轮解算 -> 四轮速度PID（2ms）-> C620。
不是大Yaw电机环，也不是航向角保持。Vx/Vy轮速反算外环、四轮PID、Kalman和RC最大速度保持原值。
PC通信/自瞄移植的两个开关仍为0，不接入控制。

参数位于application/robot_param_omni_infantry.h：

| 参数 | 初值 | 意义 |
|---|---|---|
| CHASSIS_YAW_RATE_ENABLE | 1 | 0恢复直接Wz给定，不再要求IMU参与解锁 |
| KP_CHASSIS_YAW_RATE | 0.20 | 角速度误差到追加角速度纠偏的比例 |
| KI_CHASSIS_YAW_RATE | 0.002 | 每10ms的积分系数；等效连续Ki约0.2/s |
| KD_CHASSIS_YAW_RATE | 0 | 首轮不用微分，避免放大陀螺噪声 |
| MAX_OUT_CHASSIS_YAW_RATE | 0.60rad/s | 追加纠偏上限 |
| MAX_IOUT_CHASSIS_YAW_RATE | 0.25rad/s | 积分项上限 |
| CHASSIS_YAW_COMMAND_MAX | 5rad/s | 纠偏后硬上限 |
| CHASSIS_RC_MAX_VELOCITY | 4rad/s | 操作者目标上限未变；当前最多追加0.6到4.6 |

这些是外环初值，不是已基于新实测整定的结果。内环仍235/0.02/0.1。
回中或换向清掉旧积分；回中继续以P项抑制残余转速，但不保持某个朝向。
纠偏/最终给定或轮电流饱和时，阻止继续向同一饱和方向积累积分。
每次外环更新后重新计算被恢复积分对应的实际输出，RTT积分和纠偏与执行一致。

## IMU与停机

IMU来自现有IMU_HeadingPublish：机体系Z角速度减配置偏置，单位rad/s。
CHASSIS_IMU_YAW_SIGN=1，逆时针应为正，首测必须核对；错号会正反馈。
启用角速度环后IMU必须完成500ms连续有效窗口且数据年龄<10ms。
IMU掉线、非有限值、重置/epoch变化会CHASSIS_STOP_IMU锁定，清PID；恢复后仍要停位->上位回中500ms。
IMU无效不静默退回开环。初始化完成但不能解锁时通常为蓝灯，Watch查看status.reason和imu_ready。
不要把云台上会独立转动的IMU当作底盘角速度传感器；当前是底盘板的IMU。

## 烧录（由操作者执行）

先S1中/下停机，关闭RTT Viewer、旧OpenOCD和IDE调试。该命令会烧录并复位，请在安全状态下执行。

```powershell
cd "D:\Users\Echo\Desktop\Study\RoboMaster\Study\study_code\StandardRobotpp-master"
& "C:\CLionToolchains\OpenOCD-20231002-0.12.0\bin\openocd.exe" -s "C:\CLionToolchains\OpenOCD-20231002-0.12.0\share\openocd\scripts" -f .\openocd_dap.cfg -c "adapter speed 1000" -c "program cmake-build-debug/StandardRobotpp_master.elf verify reset exit"
```

## 采集：终端1常驻

```powershell
cd "D:\Users\Echo\Desktop\Study\RoboMaster\Study\study_code\StandardRobotpp-master"
& "C:\Users\Echo\AppData\Local\Programs\PowerShell\7\pwsh.exe" -NoProfile -ExecutionPolicy Bypass -File .\start_pid_rtt.ps1 -OpenOCD "C:\CLionToolchains\OpenOCD-20231002-0.12.0\bin\openocd.exe" -Port 9091 -Speed 1000
```

只附着，不烧录、不复位、不暂停。看到rtt server监听9091后启动第二终端。

## 采集：终端2

```powershell
cd "D:\Users\Echo\Desktop\Study\RoboMaster\Study\study_code\StandardRobotpp-master"
$logFile = "logs/yaw_rate_initial_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".csv"
python .\tools\pid_rtt.py --host 127.0.0.1 --port 9091 --plot --view yaw --duration 60 --output $logFile
```

CSV同时包含四轮、电流分项、Vx/Vy外环，不需要同时开第二个采集客户端。
图上：红色操作者目标、紫色IMU实际、蓝色追加PI后的给定；下图绿色纠偏、橙色积分，均rad/s。
yaw_enabled、imu_ready和armed三者为1时才显示有效角速度曲线。
v4帧428字节不变；恢复已有yaw参数字段，航向角相关字段仍0。

首轮先不平移，用小幅摇杆左右旋转核对正负；明显反向加速、振荡或啸叫立即S1停机。
确认方向后采集：静止5秒、较低恒定左转约5秒、回中3秒、较低恒定右转5秒，重复两轮；余下可较高速度。
尽量保持各平台，第一轮别直接满杆，不与平移混在一起。落地负载测试需留足空间。
关图、Ctrl+C或停OpenOCD不等于停机器人，停止要用遥控开关。
WinError10061表示终端1没有监听，不是PID问题；烧录器被占用时先关闭另一调试程序。

完成后告诉助手“读取日志”，按新文件的实际参数、延迟、平台误差、纠偏和电流饱和综合调整。
50Hz遥测不适合判定几毫秒的时延或25Hz以上振荡，不能仅凭RMSE增加增益。
如果仍未收到新版日志，只能保留初值，不能假称已根据实测优化。

## 软件验证

tests/chassis/run_tests.ps1包含角速度纠偏方向、10ms采样保持、换向/回中积分、饱和、IMU超时/重置/NaN、恢复重新解锁、实际C遥测帧和Python图表测试。
实际烧录、IMU安装方向、闭环稳定性和参数优劣仍需硬件验证。
