# 导航目录

这里按构建边界保存两个独立的 ROS 2 Humble 工作区：

| 路径 | 用途 |
| --- | --- |
| `workspaces/z-localization/` | ZLIO 前端、定位后端、内置 Livox 驱动、地图与采集证据；当前导航主工程 |
| `workspaces/livox_driver/` | 早期单独使用的 Livox 驱动工作区 |
| `third_party/` | Livox-SDK2、Sophus、rpg_vikit、GTSAM 4.2.2 |
| `archive/root_colcon_log/` | 整理前从 `RoboMaster` 根目录运行 colcon 产生的日志 |

`rm_nav` 是分类目录，不是 colcon 工作区。两个工作区都包含名为
`livox_ros_driver2` 的包，必须分别构建、分别 source。不要从 `rm_nav`
或 `RoboMaster` 根目录执行 `colcon build`。

定位工程：

```bash
cd ~/Project/RoboMaster/rm_nav/workspaces/z-localization
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DGTSAM_DIR="$PWD/../../third_party/gtsam-4.2.2/install/lib/cmake/GTSAM"
source install/setup.bash
```

单独的驱动工作区：

```bash
cd ~/Project/RoboMaster/rm_nav/workspaces/livox_driver
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src
source install/setup.bash
```

定位工程的本机设备配置位于 `workspaces/z-localization/config/`，保存的
地图位于 `workspaces/z-localization/pcd/runtime_zlio/map.pcd`。
迁移前含旧绝对路径的 `*_old_path/` 构建、安装与日志备份已按空间清理请求删除。
当前工作区的 `build/`、`install/` 和地图、录包保留。
