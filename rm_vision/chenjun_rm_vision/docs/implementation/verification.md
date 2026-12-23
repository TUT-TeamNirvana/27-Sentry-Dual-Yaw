# 验证记录（2026-10-16）

状态：软件首版已实现，尚不能作为整机可用结论。主机为 Apple Silicon macOS，无 ROS 2/colcon，Docker daemon 未启动。

## 已实际执行

- `scripts/check_portable.sh`：27 项 unittest 全部通过；独立 C++17 策略测试编译并运行通过（-Wall -Wextra -Werror）；Python 语法编译通过；补丁幂等检查与 diff whitespace 检查通过。
- `PYTHONPATH=rm_vision_manager python3 -m rm_vision_manager.simulation`：合成时序得到 SEARCH(valid) → TRACKING(valid，辅助暂停) → SEARCH(invalid，0.3 s 真实丢失确认) → 新 token 的 SEARCH(valid)。无图像、无真实串口或云台模型。
- 从固定 rm_auto_aim HEAD 导出干净源码，应用维护补丁后再做 reverse-check：通过。全部 package.xml 可解析。
- 五个依赖 SHA 以 gitlink 固定；Hik/Mindvision 源码中存在 aarch64 构建分支及 arm64 SDK 文件（仅静态确认）。

测试涉及：优先级/最小转角、角度绕回/镜像、过期候选与反馈、候选保持/超时、错误编号/方向/token、不同真实图像稳定确认、TEMP_LOST及0.3 s重搜、ROS时钟回退策略、帧启停代次与旧帧拒绝、CRC参考向量、分包/粘包/损坏帧、载荷一致性、float32角度边界、反馈ACK关联/超时/序号绕回、模拟固件无效化与看门狗。

## 独立审查

一次独立只读审查发现两项 Important：串口/tracker 在时钟回退后拒绝新消息；旧 ACK 被重新盖时间导致反馈超时失效。已在一次修正中加入共享时间门限和 ACK 窗口策略，以先失败后通过的 Python/C++ 回归测试验证。审查没有发现已确认的 Critical；没有独立复审或实际 ROS 运行证据。

## 尚未执行

- Ubuntu 22.04 / ROS Humble 的 colcon 编译和 `scripts/check_ros.sh` 合成 DDS/TF/原 EKF 集成测试。
- 图像回放、V4L2 ioctl/真实 MJPEG 解码、四路分类精度与五路并行性能。
- 工业相机型号/SDK运行兼容性、USB拓扑、水平FOV、标定和方向误差。
- 下位机 v2 固件实现/联调、实际坐标与限位、真实目标接管率和端到端延迟。

`ros_tests/test_handoff_ros.py` 已提供给 Humble 环境运行，未在本机执行。所有默认新 launch 参数均不打开相机或真实串口；没有进行电机或云台硬件动作。

## 2026-10-21：CUADC USB 驱动移植

- 从 CUADC 多旋翼 `src/usb_cam` 复制 39 个原始文件，保存原始 SHA256 与许可证；比对确认 CUADC 源码未修改。
- 去除 output_width/output_height API、视频缩放实现及 400×325 专用配置。四实例均采用实际采集尺寸发布原始 JPEG，由 rm_search 的单槽/时间戳/代次门限控制解码。
- 当前 `scripts/check_portable.sh`：29 项 Python unittest 与 C++ 策略测试通过。新增测试覆盖四路独立话题、完整采集尺寸、错误/重复设备配置、JPEG实际长度、单槽替换/清空、前后系统校时下的帧龄计算。Python launch 语法和全部 package.xml 解析通过。
- 使用本机已有 Conda 环境的 PyYAML 实际读取 multicamera.yaml，确认四个设备为 /dev/video0、2、4、6，均请求640×480；这些仍是部署占位参数。
- 独立只读审查发现启动时固定 epoch 偏移导致校时后帧失效的问题，已改为逐帧采样时钟关系；原始 mmap 路径明确检查 monotonic timestamp flags。未发现确认的 Critical；修正后没有再次独立审查。
- 没有启动 ROS 节点、相机、SITL 或云台。Linux/ROS 编译与设备实际行为仍待目标环境验证。
