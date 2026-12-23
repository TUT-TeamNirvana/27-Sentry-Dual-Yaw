# rm_detector：传统视觉装甲板检测与数字分类模块

## 1. 来源与改动

移植自 `chenjunnn/rm_auto_aim`（`armor_detector` 包，提交 `f244d0e296327d73171311ec50bf5f88856077b1`，MIT 协议），完整版权与改动声明见 `tasks/rm_detector/THIRD_PARTY.md`。

包含内容：
- **灯条检测与配对**（`Detector`）：灰度二值化 → 轮廓筛选灯条 → 红/蓝判定 → 配对成大小装甲板。
- **数字分类器**（`NumberClassifier` + `assets/rm_detector/{mlp.onnx,label.txt}`）：透视矫正为 `20×28` 灰度 ROI，使用 OpenCV `cv::dnn`（CPU）识别 `1~5 / outpost / guard / base` 并过滤 `negative` 误检。
- **sp_vision_25 对接层**（`sp_adapter.hpp/.cpp`）：将 `rm_detector::Armor` 转为 `std::list<auto_aim::Armor>`，对齐主相机与 4 路辅相机下游数据结构。

相对上游的关键改动：
1. 移除 ROS 2 依赖，调试结构改为普通 C++ `DebugLight` / `DebugArmor`。
2. 直接接收只读 **BGR（`CV_8UC3`）** 图像（修改灰度转换与红蓝通道索引共 3 处），匹配 RK3588 MPP/RGA 的 `RK_FORMAT_BGR_888` 输出及海康/迈德威视主相机输出，无额外整图 `cvtColor` 拷贝，可直接读 DMA 视图。
3. 参数改为 `yaml-cpp` 配置（`configs/rm_detector.yaml`），不依赖 OpenVINO。
4. 命名空间为 `rm_detector`，避免与 `auto_aim::Detector` / `auto_aim::Armor` 冲突。

本轮**未修改** `sp_vision_25` 任何已有业务模块（仅顶层 `CMakeLists.txt` 增加独立编译选项 `SP_RM_DETECTOR_ONLY` 与 `add_subdirectory(tasks/rm_detector)`）。

## 2. 构建

### macOS（离线算法与等价测试）

```sh
cmake -S . -B build/rm-detector-macos -DSP_RM_DETECTOR_ONLY=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/opt/anaconda3/envs/ros2_humble
cmake --build build/rm-detector-macos -j4
```

### RK3588 / Linux ARM64（联调 USB 硬件解码 + 传统检测）

```sh
# 若启用 MPP/RGA 硬件解码，按 docs/rk3588-camera.md 设置 PKG_CONFIG_PATH / LD_LIBRARY_PATH
cmake -S . -B build/rm-detector-linux -DSP_RM_DETECTOR_ONLY=ON \
  -DSP_CAMERA_ENABLE_MPP=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PREFIX"
cmake --build build/rm-detector-linux -j4
```

不启用 MPP 时去掉 `-DSP_CAMERA_ENABLE_MPP=ON` 即可使用 V4L2 + 软件解码。

生成的独立测试程序：
- `rm_detector_equivalence_test`：配置/适配器单测，并在存在同级 `../rm_vision/vendor/rm_auto_aim/armor_detector` 时执行原版(RGB) vs 移植版(BGR) A/B 等价对比。
- `rm_detector_video_test`：视频/图片离线检测与耗时统计。
- `rm_detector_usbcamera_test`：接入 `io::USBCamera::read_frame` 的实时检测测试程序。

## 3. 后续接入主相机与 4 路辅相机

- **每线程独立实例**：`cv::dnn::Net` 不跨线程共享，4 路辅相机线程与主相机线程需各自持有独立的 `rm_detector::Detector` 实例。
- **DMA 生命周期**：使用 `io::USBCamera::read_frame(frame, timeout)` 时，必须保持整个 `sp_camera::Frame` 存活直到 `detect_sp(detector, frame.bgr)` 返回。
- **输出对齐**：`rm_detector::detect_sp(detector, bgr_img)` 返回 `std::list<auto_aim::Armor>`：
  - `points[0..3]` 为顺时针 `左上 → 右上 → 右下 → 左下`，与 `auto_aim::Solver` 的 `BIG_ARMOR_POINTS / SMALL_ARMOR_POINTS` 一致；
  - `center_norm`、`color`、`name`（`"guard" → ArmorName::sentry`）、`type`（`LARGE → big`）、`confidence`、`box` 均已填充，可直接喂给 `Solver` / `Tracker` / `Perceptron` / `Decider`。

## 4. 验证记录与边界

本机（macOS ARM64，OpenCV 4.11.0 含 `dnn`）已完成：
- `SP_RM_DETECTOR_ONLY=ON` 与 `SP_CAMERA_ONLY=ON` 均零告警编译通过。
- `rm_detector_equivalence_test` 通过：`sp_adapter` 与配置校验全部通过；在合成图及 `assets/demo/demo.avi` 上共执行 1380 次帧比对（红/蓝 × 阈值 80/150），127 块装甲板与原版 `rm_auto_aim` 结果 100% 一致。
- `rm_detector_video_test` 在 `assets/demo/demo.avi`（687 帧，蓝方，`binary_thres=80`）完成离线运行（检出 46 帧，本机平均 0.61 ms/帧，不代表 RK3588 性能）。

尚未验证（需在 RK3588 板端执行）：
- 板端 OpenCV 是否包含 `dnn` 模块；
- `rm_detector_usbcamera_test` 实机拉流（MPP/RGA 或软件解码）；
- 1 主 + 4 辅共 5 路并行时的实际 CPU 占用、帧率与延迟；
- 实机广角 USB 相机与主相机下的 `binary_thres` 及灯条/装甲板几何参数调优。
