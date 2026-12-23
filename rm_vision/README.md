# 自瞄与视觉工程

| 目录 | 工程 | 构建入口 |
| --- | --- | --- |
| `chenjun_rm_vision/` | ROS 2 视觉与自瞄工程；当前 Git checkout 是 `gaoyuheng123/rm_vision`，包含 chenjunnn 系列子模块 | 在该目录内运行 `colcon build` |
| `sp_vision_25/` | SP25 独立视觉工程，含其相机测试记录 | 在该目录内按 `readme.md` 使用 CMake 构建 |

两个工程各自保留 Git 历史和构建方式。`rm_vision` 仅用于归类，
不在这一层运行 colcon；进入对应工程后再执行构建、测试或启动命令。

## 常用入口（RK3588 哨兵）

```bash
cd /home/pi/Project/RoboMaster/rm_vision/sp_vision_25

# 完整自瞄启动（主相机 + 4路全向感知 + 串口 + TinyMPC）
./build/rk3588-unified/sp_vision_rk3588 configs/rk3588_sentry.yaml

# 仅校验配置（不开硬件）
./build/rk3588-unified/sp_vision_rk3588 configs/rk3588_sentry.yaml --check-config

# 五路相机 Web 调试台（http://<板子IP>:8080/）
./build/rk3588-unified/omni_camera_detector_debug --config=configs/rk3588_sentry.yaml --http-host=0.0.0.0 --http-port=8080
```

完整编译、测试、标定与硬件排障命令见 `sp_vision_25/readme.md`。
