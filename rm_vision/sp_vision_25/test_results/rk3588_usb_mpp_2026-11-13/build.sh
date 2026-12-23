#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
test_dir=test_results/rk3588_usb_mpp_2026-11-13
prior=test_results/rk3588_usb_2026-11-11
g++ -O2 -std=c++17 -DSP_CAMERA_HAS_MPP=1 \
  -Iio/usbcamera -I/usr/include/rockchip -I"$prior" \
  -I"$prior/deps/libuvc/include" -Ibuild/libuvc-handshake/include \
  "$test_dir/uvc_decode.cpp" "$prior/instrumented/decoder.cpp" \
  "$prior/instrumented/mpp_decoder.cpp" build/libuvc-handshake/libuvc.a \
  $(pkg-config --cflags --libs libusb-1.0 opencv4 rockchip_mpp librga) \
  -ljpeg -pthread -o build/camera-linux-test/uvc_decode
