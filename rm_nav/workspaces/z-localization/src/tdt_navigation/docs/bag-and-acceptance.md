# Bag evidence and hardware gates

Historical bags were inspected read-only, with no ROS publication. The short `mid360_live_20261107` bag has 103 CustomMsg clouds and 2069 IMU messages over about 10.34 s. The scene bag has 672 clouds and 13434 IMUs over about 67.16 s. These recordings only contain raw lidar/IMU, not TF/session/backend/commands; they do not establish the full navigation interface or field alignment. Keep them as input evidence, not full-system acceptance.

`evidence/bag-input-report.json` is a full decode of the short bag. Median scan span is about 100.25 ms, point count 19968, raw acceleration norm 0.994. Point counts match the array length; header and timebase agree; IMU and scan starts strictly increase. 102 of 103 scans have both IMU time boundaries covered; maximum observed IMU gap is 19.62 ms. Boundary coverage alone does not establish dewarping quality, and this old bag does not prove the current physical installation or time synchronization.

## Recording commands (run only with the appropriate sensors/nodes)

Use SQLite3, which is verified installed; MCAP is optional and must be detected before choosing it. Record raw input for reconstruction, and the frontend/backend evidence for synchronization diagnosis. Set a new output directory each time and measure disk/load before long recording.

```bash
cd ~/Project/RoboMaster/rm_nav/workspaces/z-localization
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic list -t
ros2 bag record -s sqlite3 -o evidence/navigation_diagnostic \
  --qos-profile-overrides-path src/tdt_navigation/config/bag_qos.yaml \
  /livox/lidar /livox/imu /tf /tf_static \
  /frontend/frame /frontend/odometry /frontend/session \
  /localization/odometry /backend_node/localization_state
```

The diagnostic list above contains real upstream endpoints. The completed software preview now adds /navigation/goal, /navigation/path, /navigation/status and /navigation/command_preview. These may be recorded with the localization topics; no firmware bridge/MCU execution evidence is implied. Preserve config files, calibration, source SHAs, topic/QoS dumps, storage-plugin versions and a map hash with every bag. Record `/clock` when present. Full `-a` recording is a separate measured I/O workload, not the default.

```bash
ros2 bag info evidence/navigation_diagnostic
python3 src/tdt_navigation/tools/check_bag.py evidence/navigation_diagnostic \
  --output evidence/navigation_diagnostic-input-report.json
```

## Offline replay and map production

Do not run a real driver in replay. Use an isolated ROS domain with `/clock` and `use_sim_time:=true` for every consumer. Existing localization replay entry, in an isolated shell:

```bash
export ROS_DOMAIN_ID=71
source /opt/ros/humble/setup.bash
source ~/Project/RoboMaster/rm_nav/workspaces/z-localization/install/setup.bash
cd ~/Project/RoboMaster/rm_nav/workspaces/z-localization
ros2 launch bringup bringup.launch.py driver:=false use_sim_time:=true \
  backend_config:="$PWD/config/nanopi_mapping.yaml" rviz:=false
```

In a second shell with the same environment/domain:

```bash
ros2 bag play evidence/navigation_diagnostic --clock
```

This old local mapping config outputs the uncalibrated IMU reference, not a calibrated chassis center; it is suitable only for sensor/LIO replay. Do not infer a field anchor or vehicle acceptance from it. Before saving a new map, set a distinct `trajectory.save_directory` in an explicit backend override to preserve the existing map. Stop odometry, call the existing save service, then validate the complete map bundle using the upstream tools documented in `src/backend/README.md` and `src/backend/tools/`. A display `map.pcd` alone is not a complete prior map.

Dynamic artifact removal, descriptor rebuild and 2D/3D map alignment require scene geometry and three measured non-collinear anchors. The stored map bundle has not been registered to the future 2D field map. Do not treat the two origins as interchangeable.

## Pending acceptance

Tasks 0,2–9 retain their hardware/ROS execution gates. Missing: calibrated IMU→Yaw-axis rotation/translation, actual 2D map and anchors/start pose, obstacle height/self filtering, uncertainty/error budget, MCU map-yaw/velocity/expiry agreement, clock mapping, firmware watchdog, vision baseline and accepted co-load limits. User supplied coaxial geometry, 0.35 m radius and 4 m/s² deceleration; these still need physical acceptance at the intended load/surface/spin rate.

Required measurements remain: scalar/vector 1 m/s limit; at least ten externally measured arrivals per mode ≤0.10 m; all map/no-map × chassis/gimbal rotation × obstacle cases; 30-minute/whole-match thermal and vision co-load runs; and detection→zero command→MCU execution→physical stop timing. No automatic movement, servo actuation, firmware modification or live performance run was performed in this software stage.
