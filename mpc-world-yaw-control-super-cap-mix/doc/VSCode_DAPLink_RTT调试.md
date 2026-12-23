# VS Code、CMSIS-DAP 与 RTT 调试

本配置只组织现有固件的编译、测试、备份、下载和日志查看，不改变业务代码。

输入：C/C++ 源码及原有 Debug（下板）/Gimbal-Debug（上板）预设。
处理：ARM GCC + CMake + Ninja 编译；本机 GCC 跑现有测试。
输出：build/<预设>/StandardRobotpp_master.elf、bin、hex。
连接顺序：板子供电 → S3 无线 Horco CMSIS-DAP → 编译 → 核对下板身份 → 备份 → 下载并校验 → RTT。
RTT 是从板子内存读日志；这里 OpenOCD 独占探针，电脑窗口通过本机 TCP 读取，不抢探针。

## 已安装与配置

ARM GCC 13.3.1、CMake 3.31.11、Ninja、OpenOCD 位于 D:/Codex/toolchains/stm32。
主机 GCC 16.2.0 位于项目 build/w64devkit/bin/gcc.exe，仅供主机测试。它来自官方 w64devkit v2.11.0，属于项目便携安装，没有改系统 PATH；重克隆不包含 build，需要重新部署。
安装包：[w64devkit-x64-2.11.0.7z.exe](https://github.com/skeeto/w64devkit/releases/download/v2.11.0/w64devkit-x64-2.11.0.7z.exe)，已校验 SHA256：54c2bb9962e8a30c8270e34c5efc3d5fee579f53087fa7d435b95fbba2af7b2b。
ARM GCC 为已有便携工具；VS Code 和任务显式指定路径，任务只修改自己的进程 PATH。
VS Code C/C++、CMake Tools 已有；此次安装 Cortex-Debug 1.12.1 及其依赖。
PowerShell 7 运行任务。VS Code 打开 D:/Project/up，终端菜单“运行任务”选择对应项目。
修复了原 settings.json 中缺失的逗号；IntelliSense 使用 ARM 编译器及 Debug/compile_commands.json。

## 可直接运行的命令

以下在项目根目录运行：

```powershell
pwsh -File tools/debug_chain.ps1 -Action Build -Preset Debug
pwsh -File tools/debug_chain.ps1 -Action Build -Preset Gimbal-Debug
pwsh -File tools/debug_chain.ps1 -Action Test
pwsh -File tools/debug_chain.ps1 -Action Backup
```

Backup 会短暂停住 CPU，读取芯片 UID、Flash 容量及整片 Flash，然后恢复原来的运行/暂停状态。
备份文件及身份记录、SHA256 留在 build/flash-before-时间.*；读取失败会尝试恢复 CPU 状态。
读取容量后要求备份长度完全一致。哈希计算失败也会阻止下载。

先确认连接的是下板，再使用 Backup 输出的真实 UID：

```powershell
pwsh -File tools/debug_chain.ps1 -Action FlashChassis -ExpectedUid 'xxxxxxxx-xxxxxxxx-xxxxxxxx'
```

上面的 x 是格式示意，必须替换成实际 UID。该命令只允许 Debug/CHASSIS；没有 UID 会立即拒绝。
同一个 OpenOCD 会话核对 UID、备份、计算 SHA256 后，才下载、verify 并 reset。
默认绑定已识别探针 serial 134244635068；更换探针需修改 openocd_dap.cfg 并重新核对板身份。
UID 代表这颗芯片，无法自动识别板子装在机器人哪一层；物理上下板仍需人工确认。
没有提供上板下载任务，避免把固件写错板子。

## RTT 与窗口

先在一个终端启动服务器，保留运行：

```powershell
pwsh -File tools/debug_chain.ps1 -Action RTT
```

再在另一个终端读取日志或打开仓库原有的 Tk 曲线窗口：

```powershell
pwsh -File tools/debug_chain.ps1 -Action Capture -Channel 0 -Seconds 10
pwsh -File tools/debug_chain.ps1 -Action Viewer
```

通道 0/TCP 9090 是文本；通道 1/TCP 9091 是现有底盘 PID 二进制数据。
Viewer 调用原有 tools/pid_rtt.py --plot，从 TCP9091 读取并保存 CSV。它是仓库 Tk 查看器，不能称为 SEGGER RTT Viewer。
配置也提供 TCP9092 对应通道2；只有固件实际注册该通道时才有数据，当前基线未承诺该通道存在。
抓取原始通道1的 .log 是二进制，应使用 pid_rtt.py 解码，不能按文本解释。
现成外部 RTTView 的 OpenOCD Tcl 包装每次读内存会 halt/resume，未用于实时控制日志。
RTT 服务器本身不发 halt/reset/resume；关闭服务器用 Ctrl+C。下载或 Cortex-Debug 前必须关闭它。

## VS Code 断点调试

运行面板选择 Attach Debug 或 Attach Gimbal-Debug。使用对应 ELF 符号；不会下载或复位。
断点调试连接会暂停 CPU，因此不要用它替代持续运行的 RTT 采集；本次没有验证 F5 界面连接。

## 本次验收（2026-11-29）

已实跑统一脚本：Debug、Gimbal-Debug 编译成功；control、board_link、vision_protocol、vision_scan 四组现有测试通过。
Debug：RAM 81408 B / Flash 182432 B；Gimbal-Debug：RAM 63432 B / Flash 174668 B。既有编译警告仍存在。
已校验 PowerShell 语法、VS Code JSON、扩展安装，以及缺少 UID 时 FlashChassis 会在访问设备前拒绝。
未完成当前硬件备份、烧录、回读与 GUI 实收：普通沙箱无法访问 USB；允许访问设备后识别到探针，但 CMD_INFO failed。
需先重插/恢复无线探针，再依上述顺序做实机验收。此次没有写入 Flash；不能把配置完成当作链路已经全部实测。
