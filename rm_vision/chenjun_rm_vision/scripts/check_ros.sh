#!/bin/sh
set -eu
# Source /opt/ros/humble/setup.sh and workspace/install/setup.sh first.
cd "$(dirname "$0")/.."
python3 scripts/prepare_dependencies.py
# An isolated domain for synthetic DDS inputs; no cameras or serial devices are opened.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-187}"
python3 -m unittest discover -s ros_tests -v
