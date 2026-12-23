# Native build commands

Run from the sp_vision_25 repository root. System dependencies were used as found;
no system package or kernel setting was installed/changed. Exit records and full
compiler output are alongside this file. Initial MPP compilation failed because
the installed pkg-config metadata omitted `/usr/include/rockchip`; the explicit
header-directory invocation below linked successfully.

```sh
cmake -S . -B build/camera-linux-test -DSP_CAMERA_ONLY=ON \
  -DSP_CAMERA_ENABLE_MPP=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS=-I/usr/include/rockchip
cmake --build build/camera-linux-test -j4

python3 test_results/rk3588_usb_2026-11-11/instrument_sources.py
g++ -O2 -std=c++17 -DSP_CAMERA_HAS_MPP=1 \
  -Iio/usbcamera -I/usr/include/rockchip -Itest_results/rk3588_usb_2026-11-11 \
  test_results/rk3588_usb_2026-11-11/pipeline_bench.cpp \
  test_results/rk3588_usb_2026-11-11/instrumented/decoder.cpp \
  test_results/rk3588_usb_2026-11-11/instrumented/mpp_decoder.cpp \
  test_results/rk3588_usb_2026-11-11/instrumented/v4l2_capture.cpp \
  $(pkg-config --cflags --libs opencv4 rockchip_mpp librga) -pthread \
  -o build/camera-linux-test/pipeline_bench

g++ -O2 -std=c++17 -Iio/usbcamera -I/usr/include/rockchip \
  test_results/rk3588_usb_2026-11-11/camera_bench.cpp \
  build/camera-linux-test/io/usbcamera/libsp_usb_camera.a \
  $(pkg-config --cflags --libs opencv4 yaml-cpp rockchip_mpp librga) -pthread \
  -o build/camera-linux-test/camera_bench

g++ -O2 -std=c++17 -DSP_CAMERA_HAS_MPP=1 \
  -Iio/usbcamera -I/usr/include/rockchip -Itest_results/rk3588_usb_2026-11-11 \
  test_results/rk3588_usb_2026-11-11/replay_jpeg.cpp \
  test_results/rk3588_usb_2026-11-11/instrumented/decoder.cpp \
  test_results/rk3588_usb_2026-11-11/instrumented/mpp_decoder.cpp \
  $(pkg-config --cflags --libs opencv4 rockchip_mpp librga) -pthread \
  -o build/camera-linux-test/replay_jpeg

cmake -S test_results/rk3588_usb_2026-11-11/deps/libuvc \
  -B build/libuvc-handshake -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_BUILD_TARGET=Static -DBUILD_EXAMPLE=OFF -DBUILD_TEST=OFF -DBUILD_TESTING=OFF
cmake --build build/libuvc-handshake -j4

g++ -O2 -std=c++17 \
  test_results/rk3588_usb_2026-11-11/uvc_probe.cpp \
  $(pkg-config --cflags --libs libusb-1.0) -o build/camera-linux-test/uvc_probe

g++ -O2 -std=c++17 \
  -Itest_results/rk3588_usb_2026-11-11/deps/libuvc/include -Ibuild/libuvc-handshake/include \
  test_results/rk3588_usb_2026-11-11/uvc_bandwidth.cpp build/libuvc-handshake/libuvc.a \
  $(pkg-config --cflags --libs libusb-1.0 opencv4) -ljpeg -pthread \
  -o build/camera-linux-test/uvc_bandwidth
```

libuvc was shallow-cloned from its official repository into the test directory,
at `f1434af4b7040988de716b8b95f85d4d58c0219f`. Its source and licenses are kept
in `deps/libuvc/`; no system installation was performed.

The MPP stage instrumentation measures input copy/synchronization, task submission,
completion and output metadata checks. RGA instrumentation measures layout checking,
conversion and RGB CPU-access synchronization. These stage boundaries are explicit
in the generated source; neither timer is a camera-to-control latency metric.
