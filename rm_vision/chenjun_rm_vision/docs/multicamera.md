# 四路搜索与主相机接管

需求基线是仓库上一级的 HANDOFF.md。代码位于 feat/multicamera-search 分支；原 vision_bringup.launch.py 仍是单相机入口。新路径是可审查的首版实现，尚未在 Linux/ROS、下位机或 RK3588S 上验证。

## 源码与构建

五个 vendor 子模块的 gitlink 固定了依赖提交。`patches/rm_auto_aim-managed-handoff.patch` 是针对固定 rm_auto_aim 提交的维护补丁；`prepare_dependencies.py` 核对提交并幂等应用，不重置本地改动。补丁应用后 submodule 显示 modified 是预期行为；修改补丁后应重新导出并检查，不能只保留 vendor 内的改动。

在 Ubuntu 22.04 / ROS 2 Humble 上，先配置 ROS 和 rosdep，再执行：

```bash
cd /path/to/ros_ws/src
git clone --recurse-submodules <your-repository-containing-this-branch> rm_vision
cd rm_vision
python3 scripts/prepare_dependencies.py
cd /path/to/ros_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

当前变更尚未发布到远程，因此不要用上游 chenjunnn/rm_vision 的 main 代替本分支；可以把包含 git 元数据及子模块的当前工作副本带到目标机器。Dockerfile 也从本地上下文构建，不再拉取浮动 main。

静态检查显示 Hik 和 Mindvision 上游 CMake 都有 aarch64 分支，仓库内均带 arm64 SDK 库；这不代表具体相机型号、RK3588S USB 栈或 SDK 运行兼容性已经通过验证。

## 模块与话题

| 模块 | 输入 | 输出 |
|---|---|---|
| rm_search 四实例 | CUADC usb_cam 原始 MJPEG 话题、/search/enabled、/vision/detect_color | /search/armors：编号、置信度、像素中心、底盘相对 yaw |
| rm_vision_manager | /search/armors、/tracker/observation、/vision/feedback | /vision/command、/vision/handoff、/search/enabled |
| 扩展 armor_tracker | /detector/armors、TF、/vision/handoff | /tracker/observation：候选 token、真实匹配状态/时间、稳定状态和同帧 target |
| vision_serial_v2 | 仅 /vision/command | v2 串口、/vision/feedback、/vision/detect_color、TF |

四路 USB 采集现在复用从 CUADC 多旋翼项目复制的 `third_party/usb_cam`。移除了视频缩放参数与实现，不沿用 CUADC 的 400×325 发布配置或内参；每路按配置的实际采集尺寸发布原始 MJPEG。来源与本地改动见该包的 `CUADC_SOURCE.md`。

辅助 detector 直接复用原 Detector/NumberClassifier，输入 RGB 图像；没有 CameraInfo、PnP 或辅助 EKF。每路为独立 usb_cam 采集节点和 rm_search 检测节点；rm_search 使用一个压缩帧单槽和检测线程、独立分类器，首版不采用 NPU，也不承诺四路实时性能。

CUADC usb_cam 使用 V4L2 mmap 采集 MJPEG、排空陈旧帧，并保留采集时间戳；rm_search 接收 `/aux/<方向>/image_raw/compressed`。采集一直开启，TRACKING 期间驱动持续 dequeue/requeue，搜索节点丢弃压缩帧且不解码；恢复通过采集时间、单槽队列和启停代次拒绝旧帧。时间戳采用驱动保留的本机 epoch 时间，硬件采集与搜索应在同一台机器运行。

`rm_search` 单独运行时仍可选择原 `input_backend=v4l2` 直采路径（要求 monotonic capture timestamp）；整套 multicamera.launch.py 已使用复制的 usb_cam 路径。驱动错误直接报错退出，不自动重连或降级。设备名示例 `/dev/video0/2/4/6` 只是占位，部署建议使用实际 `/dev/v4l/by-id/`。

## 配置与运行

编辑 `rm_vision_bringup/config/multicamera.yaml`：分辨率/帧率、设备路径、真实水平视场角、安装 yaw、镜像，以及编号优先级。priority_ids 与 priority_ranks 一一对应，rank 越小越优先，默认全部同级。115°暂按水平视场角填写，须先确认；线性映射只做粗引导。

```bash
# ROS 模拟串口 + 管理器 + 主跟踪器；不开相机和真实串口
ros2 launch rm_vision_bringup multicamera.launch.py

# 合成检测输入测试：真实 DDS、TF、原 EKF 跟踪器；不开相机/真实串口
cd /path/to/ros_ws/src/rm_vision
scripts/check_ros.sh

# 仅检查四路原始压缩图像发布；此命令会打开四台 USB 相机
ros2 launch rm_vision_bringup aux_usb_cameras.launch.py

# 有相机但仍使用模拟串口：验证图像与状态切换，不代表真云台接管
ros2 launch rm_vision_bringup multicamera.launch.py hardware:=true camera:=hik

# 协议与固件一致、坐标检查完成后才用于实际联调
ros2 launch rm_vision_bringup multicamera.launch.py hardware:=true simulate_serial:=false camera:=hik
```

`camera:=mv` 选择 Mindvision。原相机标定与固定外参沿用 node_params.yaml / launch_params.yaml 的示例，部署前必须替换。模拟串口的姿态为合成数据，不能用来验证实际图像的底盘方向。

SEARCH 按编号和转角选一个候选，保持最多 2 s，避免来回跳转；只有新候选 token 才复位主跟踪器。初始化和 SEARCH 期间按编号及 base_link 方向门限筛选；TRACKING 只保留同编号约束，允许目标移动离开最初方向。管理器要求多张不同时间的真实稳定观测，重复消息不计数。TEMP_LOST 预测允许短暂继续，但0.3 s 丢失时钟始终来自最后真实观测，不叠加原丢失等待。

## 验证边界与后续验收

本机可执行：

```bash
scripts/check_portable.sh
PYTHONPATH=rm_vision_manager python3 -m rm_vision_manager.simulation
```

该回放用合成编号和目标状态验证状态/协议闭环，没有图像。`ros_tests/test_handoff_ros.py` 是待 Humble 环境运行的 DDS/TF/主跟踪器测试；本机不能运行，不能将其当作已通过证据。

尚需完成：Linux/ROS 编译和集成测试；单路与四路真实 MJPEG 回放；中心/边缘/不同距离的方向误差；相机 SDK 和五路 USB 负载；实际下位机协议、坐标、限位和接管延迟；RK3588S 帧率、功耗及切换延迟。没有执行电机或云台硬件动作。
