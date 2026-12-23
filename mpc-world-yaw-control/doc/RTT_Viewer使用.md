# SEGGER RTT Viewer替代采集界面的准备

## 已完成

2026-10-31从SEGGER官网下载J-Link Software and Documentation Pack（J-Link DLL/Viewer版本9.90，构建2026-10-28），安装包Authenticode签名Valid，签名者SEGGER Microcontroller GmbH。使用7-Zip解压为免安装目录，没有安装或替换USB驱动，没有修改底盘固件或PID参数。

软件位置：D:/Users/Echo/Desktop/Study/RoboMaster/tools_downloads/SEGGER/JLinkPortable/JLinkRTTViewer.exe。
快捷方式：D:/Users/Echo/Desktop/Study/RoboMaster/RTT Viewer.lnk。
原始官方安装包保留在同级SEGGER目录，可供之后正常安装。免安装版已实际启动并核对配置，未声称为官方单独发行的便携版。

## 预设启动

双击RoboMaster目录的RTT Viewer快捷方式，或在PowerShell执行：

```powershell
cd "D:\Users\Echo\Desktop\Study\RoboMaster\Study\study_code\StandardRobotpp-master"
& "C:\Users\Echo\AppData\Local\Programs\PowerShell\7\pwsh.exe" -NoProfile -ExecutionPolicy Bypass -File .\start_rtt_viewer.ps1
```

启动先显示连接配置，不自动连接。已在UI实际核对：USB、STM32F407IG、SWD、1000kHz；RTT搜索范围起始0x20000000、长度0x20000（128KiB）；Force go on connect未勾选。源码编译后RTT地址可能变化，因此用搜索范围，不硬编码某次ELF的控制块地址。

## 连接和日志

本次用户明确电脑端无线烧录器未连接，要求先完成软件配置。因此没有实测CMSIS-DAP识别、读目标SRAM或通道1日志保存。设备之前为CMSIS-DAPv2 FAED:4873，官方说明J-Link软件支持CMSIS-DAPv1/v2，但RTT支持有限、吞吐量受限，已测试设备清单只有NXP MCU-LINK系列；不能据此保证当前无线烧录器兼容。

接上烧录器后先S1中/下位停机，关闭现有OpenOCD/IDE调试，避免同一烧录器被占用。打开Viewer，在上述配置中连接。如果提示找不到J-Link/探针，需要核实CMSIS-DAP是否被识别，不要刷烧录器固件或更换驱动来强行兼容。若确实不兼容，现有OpenOCD方案仍保留。

连接成功后，通过Logging → Start Data Logging...记录通道1，停止时使用对应Stop Data Logging。通道0的Terminal Logging不是PID数据。推荐保存到工程logs目录，文件名例如rtt_viewer_body_20261031.bin，避免覆盖旧日志。不要同时运行Python采集器或其它RTT读者，以免争抢通道。

目前目标程序在通道1发送PID1/v4二进制帧（428字节/帧，50Hz），Viewer可保存数据，但不会自动解析自定义协议成PID曲线或CSV。它的16个虚拟终端都属于通道0，不能把Terminal 1当成物理RTT通道1。Data Logging文件可能带文本头尾；之后告诉助手日志路径，助手读取二进制并校验PID1长度、版本、CRC再做分析，不能直接当作CSV读取。

Viewer不是波形绘图上位机。本次替换准备仅针对可视化的连接/采集入口，未迁移为J-Scope协议，也没有为显示文本额外增加目标端printf。原Python工具保留作兼容和后续离线分析，不必在Viewer采集时启动它。

## 官方依据

- https://kb.segger.com/J-Link_Software_CMSIS-DAP
- https://kb.segger.com/J-Link_RTT_Viewer
- https://www.segger.com/downloads/jlink/

2026-10-31现场验证：Viewer9.90已启动、连接参数已核对；当时用户未接烧录器，尚未完成端到端采集测试。

## 2026-11-01：误删恢复与连接实测

从同一SEGGER官方地址重新下载9.90（安装包90059904字节），Authenticode为Valid；恢复上面的解压目录及RoboMaster目录快捷方式，没有安装USB驱动或改写烧录器固件。

- Windows已识别Horco CMSIS-DAP v2，FAED:4873，序列号7AFC8F2E，USB接口状态OK。
- 沙箱外J-Link Commander执行ShowEmuList USB仍为空；Viewer实际连接也提示No probes connected via USB。当前组合不能直接使用Viewer连接，不是填写IP或修改RTT地址能解决的问题。
- OpenOCD0.12通过同一无线探针只读连接成功：DPIDR 0x2ba01477，Cortex-M4，CPU为running。
- 实际板上RTT控制块0x2000a598，up/down均3个槽，但只有通道0配置：Terminal上行1024字节、下行16字节。通道1未激活。
- 临时19091端口读取3秒，未收到PID1帧。连接测试CSV为logs/rtt_linkcheck_20261101_143103.csv，仅表头，不能用于PID调参。
- 本地当前ELF的_SEGGER_RTT位于0x2000cc14，与本次板上活动控制块不同；不能把板上运行程序认作当前编译产物。
- 所有OpenOCD测试进程已退出，不占用探针。未执行烧录、复位、halt、resume或内存写入。

下一步由操作者安全停机并烧录当前固件，再使用start_pid_rtt.ps1与pid_rtt.py采集通道1；完整命令见《整车角速度环与RTT调试.md》。Viewer软件已恢复，但当前无线探针与Viewer的识别问题仍存在。
