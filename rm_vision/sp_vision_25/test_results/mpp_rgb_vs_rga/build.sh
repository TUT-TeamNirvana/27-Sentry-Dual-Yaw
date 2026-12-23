#!/bin/bash
set -euo pipefail
root=test_results/mpp_rgb_vs_rga
g++ -O2 -std=c++17 -Iio/usbcamera -I/usr/include/rockchip -I"$root" "$root/bench.cpp" "$root/rga_decoder.cpp" "$root/rgb_decoder.cpp" $(pkg-config --cflags --libs opencv4 rockchip_mpp librga) -pthread -o build/camera-libuvc-linux/rgb_vs_rga_bench
