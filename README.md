# 27赛季大小yaw哨兵

本仓库保存 RoboMaster 工作区的源码、配置、模型、地图和随工程提供的依赖。各工程独立构建。

| 目录 | 内容 |
| --- | --- |
| [rm_vision](rm_vision/README.md) | sp_vision_25、chenjun_rm_vision、相机测试与标定 |
| [rm_nav](rm_nav/README.md) | z-localization、tdt_navigation、Livox 驱动、备选工程和第三方源码 |
| [mpc-world-yaw-control](mpc-world-yaw-control/README.md) | STM32 控制工程 |
| [mpc-world-yaw-control-super-cap-mix](mpc-world-yaw-control-super-cap-mix/) | 另一份控制工程工作区快照 |

原仓库及其已检出的子模块按普通文件保存。各目录保留原有许可文件。构建、安装、日志、原始录包和相机测试抓帧不随仓库分发。部署前请核对各工程配置中的设备、路径、坐标系与标定参数。
