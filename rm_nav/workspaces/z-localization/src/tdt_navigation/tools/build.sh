#!/usr/bin/env bash
set -euo pipefail
workspace=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
nav_root=$(cd "$workspace/../.." && pwd)
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$workspace"
colcon build --symlink-install --executor sequential --packages-up-to bringup tdt_navigation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DTDT_NAV_KIT_SOURCE_DIR="$nav_root/third_party/tdt-nav-kit-b85e90d" \
  -DGTSAM_DIR="$nav_root/third_party/gtsam-4.2.2/install/lib/cmake/GTSAM" \
  -DCMAKE_PREFIX_PATH="$nav_root/third_party/navigation-deps" \
  --parallel-workers 1
