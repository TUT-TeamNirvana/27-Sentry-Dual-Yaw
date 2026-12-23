> 当前本地配置为底盘 C 板测试版：四角全向轮 FL1/FR2/RR3/RL4，DBUS双拨杆安全解锁、CAN2板间通信、IMU固定参考方向平移、小陀螺（平移70%）、航向保持/角速度外环、S型指令、轮速和微分滤波、前馈及红蓝绿状态灯；大Yaw暂不启用。操作见[底盘双板调试说明](doc/底盘双板调试.md)，新增功能实测见[底盘稳定控制实测](doc/底盘稳定控制实测.md)。

# StandardRobot++

本地新增：通过SWD无线烧录器和OpenOCD RTT记录四轮目标/反馈及PID参数，支持Python实时曲线与CSV，见[SWD无线PID日志](doc/SWD无线PID日志.md)。

<div align=center>

![Logo](./doc/pic/Logo6.png)

[![Author](https://img.shields.io/badge/Author-小企鹅-orange.svg)](https://gitee.com/Ljw0401)
[![Maintainer](https://img.shields.io/badge/Maintainer-YZX-orange.svg)](https://gitee.com/yuan-zaixiu)
[![Collaborator](https://img.shields.io/badge/Collaborator-WHR-orange.svg)](https://gitee.com/Harry_Wong)
[![Collaborator](https://img.shields.io/badge/Collaborator-furrry-orange.svg)](https://gitee.com/furrry)

![language](https://img.shields.io/badge/language-C-blue.svg)
![license](https://img.shields.io/badge/license-MIT-green.svg)

[![commit](https://svg.hamm.cn/gitee.svg?user=SMBU-POLARBEAR&project=StandardRobotpp&type=commit)](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp)
[![fork](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp/badge/fork.svg?theme=dark)](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp)
[![star](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp/badge/star.svg?theme=dark)](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp)
[![release](https://svg.hamm.cn/gitee.svg?user=SMBU-POLARBEAR&project=StandardRobotpp&type=release)](https://gitee.com/SMBU-POLARBEAR/StandardRobotpp)

</div>

## 简介

> 也许不是最好的？但一定是最适合上手的C板电控框架！

本项目的计划是基于 DJI StandardRobot 的基础上改造成一个更适合北极熊uu们的通用型机器人代码框架。

本框架致力于实现不同类型的机器人的代码通用化，只需要选择底盘云台的类型，修改一下对应物理参数即可实现对机器人的适配。

## 配套套件

- [StandardRobot++ Tool](https://gitee.com/SMBU-POLARBEAR/Serial_Port_Assistant) 上位机调试工具，可用于可视化查看机器人状态及相关参数，便于调试。
- [ROS2_StandardRobot++](https://gitee.com/SMBU-POLARBEAR/ROS2_StandardRobotpp) ROS2驱动包，可用于实现上位机对机器人的控制。

## 模块支持

详细信息请参考 [StandardRobot++ 框架](./doc/framework.md)

### 主要模块

- **Robot cmd**\
  机器人控制模块：
  - [x] 大疆电机
  - [x] 达妙电机
  - [x] 瓴控电机
  - [x] 小米电机
  - [x] 超级电容控制板
  - [x] 板间通信(CAN)
  - [x] PWM 控制舵机
  - [x] PWM 控制气泵
- **Chassis**\
  底盘模块：
  - [x] 麦轮底盘
  - [x] 全向轮底盘
  - [ ] 舵轮底盘
  - [x] 平衡底盘
- **Gimbal**\
  云台模块：
  - [x] yaw-pitch 直连云台
  - [ ] yaw直连-pitch丝杆 云台
  - [ ] yaw-pitch 丝杆云台
- **Shoot**\
  发射机构模块：
  - [x] 摩擦轮+拨弹盘
  - [ ] 摩擦轮+弹鼓+推杆
- **Communication**\
  通信模块：
  - [x] 板间通信(4pin uart2)
  - [x] 上下位机通信
- **Music**\
  音乐模块：
  - [x] 开机声
  - [ ] 报错音
  - [ ] 裁判系统接入提示音
  - [x] 《卡农》
  - [x] 《天空之城》
  - [x] 《恭喜发财》
  - [x] 《好运来》
  - [x] 《See You Again》
  - [x] 《Unity》
  - [x] 《你》

## 开发工具

使用 VS Code 编辑源码并保存，使用 CLion 完成 CMake 配置、ARM GCC 编译和 OpenOCD 烧录。

当前烧录目标为 `StandardRobotpp_master`，使用 CLion 的 `Debug` 配置；构建目录为 `cmake-build-debug/`。运行前由 CLion 自动构建，固件为该目录中的 `StandardRobotpp_master.elf`。

RTT 文本日志和 50 Hz 底盘遥测使用工程根目录中的 OpenOCD 脚本，以及 `tools/pid_rtt.py`；采集前结束占用烧录器的 CLion 调试会话。

`.vscode` 文件夹已经提供了很多非常好用的插件，在`扩展`页面输入 `@recommended` 即可获取这些插件，点击安装即可。

## 欢迎贡献

如果你发现了本项目中的问题和可优化的点，可用创建issue进行讨论。

并且fork本项目后提交pr来贡献你的代码。

我们的管理员审核后会将你的代码合并进来。

> ***贡献代码时请参照 [注意事项](./doc/注意事项.md/#贡献代码) 中的贡献代码部分。***
>
> 编写代码时参考[API](./doc/API.md)

## 开发日志

[LOG.md](./doc/LOG.md) 记录了大家在开发过程中的各种奇思妙想和经验。多翻一翻或许能发现惊喜哦。大家有什么想法也都可以往里面写。

[API.md](./doc/API.md) 为开发过程中所使用的模块接口标准，若在编写代码时发现代码与标准冲突，基于本标准修改代码。

## 后续计划

具体要做的事情在[TODO](./doc/TODO.md)中

## 致谢

感谢各个战队的代码开源，所有本框架涉及到的主要的参考资料位于[reference.md](./doc/reference.md)

## 附录

本文的详细补充内容写在 [附录](./doc/appendix.md) 中。

如发现本项目中的问题，请添加至[问题列表](./doc/questions.md)并与相关负责人联系，如果有解决方案可以提交pull request。

## 通讯信息

- 作者 `小企鹅` 微信：18968748997 QQ：1357482552
- 交流群
  > ![qrcode](./doc/pic/qrcode_1743387096263.jpg)
