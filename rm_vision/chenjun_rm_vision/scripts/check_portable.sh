#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
python3 -m unittest discover -s tests -v
binary=$(mktemp /tmp/rm_vision_policy.XXXXXX)
trap 'rm -f "$binary"' EXIT
${CXX:-c++} -std=c++17 -Wall -Wextra -Werror -pthread \
  -I rm_search/include -I rm_vision_interfaces/include -I third_party/usb_cam/include tests/test_policies.cpp -o "$binary"
"$binary"
python3 -X pycache_prefix=/tmp/rm_vision_pycache -m compileall -q rm_vision_manager rm_vision_bringup/launch scripts ros_tests
python3 scripts/prepare_dependencies.py
git diff --check
git diff --cached --check
git -C vendor/rm_auto_aim diff --check
