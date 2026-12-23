# RK3588 USB MJPEG camera port

## Scope and source

The independent C++ camera target implements V4L2 MJPEG capture, per-camera MPP
contexts, same-size RGA BGR conversion, bounded DMA output pools and latest-frame
slots. `software` uses the same compressed V4L2 input and OpenCV JPEG decoding.
`opencv` keeps the existing VideoCapture backend. No backend silently falls back.
The decoder was adapted from the sibling rm_vision checkout at cf3c720; attribution
and its MIT license are in `io/usbcamera/THIRD_PARTY.md`.

This phase is code and compilation only. No executable, test case, camera,
performance comparison or hardware validation has been run for this port.

## Build on macOS (software core and compatibility backend)

From the repository root, with OpenCV and yaml-cpp available:

```sh
cmake -S . -B build/camera-macos -DSP_CAMERA_ONLY=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/opt/anaconda3/envs/ros2_humble
cmake --build build/camera-macos -j4
```

Targets: `sp_usb_camera` and `usb_capture_cli`. This build does not require
OpenVINO, ROS, industrial camera SDKs, MPP or RGA. V4L2 is Linux-only; the macOS
build rejects its `software` and `mpp` capture backends rather than emulating them.
The standalone decoder software implementation is compiled on both platforms.

## Build natively on Linux ARM64

Use a vendor kernel with compatible MPP/RGA drivers and its device permissions.
Fixed dependency sources inherited from the previous implementation:

- MPP: https://github.com/rockchip-linux/mpp commit
  `9b56348cc61393c84662e6d6dd78feae67773a36`.
- librga: https://github.com/airockchip/librga commit
  `2b32edcb97b601b25683e2941d888c8515da6d55` (1.10.6).

MPP can be built and installed with CMake into a project-local prefix. The pinned
librga repository provides `include/` and `libs/Linux/gcc-aarch64/librga.so`;
install those under the same prefix and provide a `librga.pc` containing its
include/library paths, `Version: 1.10.6`, and `Libs: -L${libdir} -lrga`.
These userspace libraries do not install the kernel drivers.

```sh
# PREFIX is the absolute project-local dependency installation directory.
export PKG_CONFIG_PATH="$PREFIX/lib/pkgconfig:$PREFIX/lib64/pkgconfig"
export LD_LIBRARY_PATH="$PREFIX/lib:$PREFIX/lib64:${LD_LIBRARY_PATH:-}"
cmake -S . -B build/camera-linux -DSP_CAMERA_ONLY=ON \
  -DSP_CAMERA_ENABLE_MPP=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PREFIX"
cmake --build build/camera-linux -j4
```

Without MPP/RGA use a separate build directory and omit
`SP_CAMERA_ENABLE_MPP=ON`; Linux then builds V4L2 plus software decoding.
Configuration fails if MPP was requested but its pkg-config modules are missing.
For the full Tongji build omit `SP_CAMERA_ONLY`; its original inference, SDK and
ROS dependencies still apply and are outside this phase.

Cross-compilation uses `cmake/linux-aarch64.cmake` with explicit
`CMAKE_C_COMPILER`, `CMAKE_CXX_COMPILER`, `CMAKE_SYSROOT`, target OpenCV/yaml-cpp
and target pkg-config metadata. Set `PKG_CONFIG_SYSROOT_DIR` and
`PKG_CONFIG_LIBDIR` to that sysroot; do not let it select macOS libraries.
There is no complete Linux ARM64 sysroot/toolchain in this workspace today.

## Integration and configuration

Copy `usb_cameras` from `configs/usb_rk3588.yaml` into the sentry YAML used by
`sentry_multithread`. Existing constructor keys video0/video2/video4/video6 stay
valid; each key maps to a stable device path, role and actual capture mode.
The example's 1600x1300 at 10 fps is provisional, not a verified camera mode.
V4L2 reports its negotiated mode and rejects a size/format/frame-rate mismatch
(frame-rate tolerance: 1% or 0.05 fps). It requests four MMAP capture buffers.
Per-camera defaults: BGR output pool 3, JPEG capacity 8 MiB, decode deadline
100 ms, frame freshness 200 ms. Exposure/gamma/gain default to unchanged on the
V4L2 backends; explicit exposure is in V4L2 native units, not microseconds.

`read_frame(Frame&, timeout)` returns frame/timeout/stopped/error. Keep the whole
Frame until the last image consumer finishes: Mat copies alone do not own the
DMA lease. DMA-backed BGR views are read-only inputs. The compatibility
`read()` overloads clone into Mat-owned storage and return an empty image on
no frame/error; `error()` exposes the failure. Do not use both readers on the
same camera concurrently.

`Perceptron` holds each frame through synchronous detection and uses timed reads;
its destructor can exit without waiting indefinitely for an image. Its thread
lambdas capture camera pointers by value. V4L2 capture polls at 100 ms, and failure
or stop closes both latest-frame slots, waking consumers. Pool exhaustion drops
the new frame; invalid JPEG/layout does not reach detection. Fatal MPP/RGA errors
isolate the context; no automatic reconnect or software fallback is performed.
MPP destroy and synchronous RGA remain subject to driver completion behavior.
The legacy VideoCapture backend's capture-thread shutdown still depends on its
backend returning from read; OpenCV does not offer a portable cancellation API
for local cameras. Use the Linux V4L2 software/mpp backends for bounded polling.

A monotonic V4L2 timestamp is converted using an observed CLOCK_MONOTONIC to
steady_clock offset. Other timestamps use host dequeue time and are marked as
such. Neither is claimed to be the camera exposure midpoint. The OpenCV backend
marks its time as host-after-read, which includes its own decoding latency.

The standalone `usb_capture_cli` accepts a config and one or more camera keys.
It is provided for later integration work; it has only been compiled in this phase.

Roles label frames and preserve the existing Decider input string. Tongji's
left/right/else angular mapping remains unchanged: naming four cameras does not
implement four-direction calibration. Navigation, shooting, main tracking,
model inference and search policy were not migrated from the old framework.

## Compilation evidence

See `rk3588-camera-build.md`. Local full logs and object/binary outputs are under
`build/rk3588-port` and `build/camera-macos` (ignored by Git).

## Optional libuvc adapter

For the small-endpoint userspace capture backend and its integration-only build
record, see [libuvc-camera-adapter.md](libuvc-camera-adapter.md).
