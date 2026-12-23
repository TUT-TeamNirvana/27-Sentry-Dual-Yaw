# Compilation record — 2026-11-11

Branch: `feat/rk3588-usb-decode`, base Tongji commit
`bd9f5e798fa3c6dd3b483ae6627796afb41c608d`.
Build host: Darwin arm64, AppleClang 21.0.0 (clang-2100.4.1.1), C++17.
Dependencies: OpenCV 4.11.0 and yaml-cpp 0.8.0 from
`/opt/anaconda3/envs/ros2_humble`. This prefix supplies C++ dependencies only;
the independent module does not initialize or link ROS.

| Action | Exit | Result |
| --- | --- | --- |
| CMake camera-only Release configuration | 0 | Generated macOS build |
| CMake build, `-Wall -Wextra` | 0 | `libsp_usb_camera.a`, `usb_capture_cli` linked |
| Compile modified `perceptron.cpp` with `clang++ -c` | 0 | ARM64 `perceptron.o`; not a linked sentry executable |
| MPP/RGA `clang++ -fsyntax-only -Wall -Wextra` | 0 | Header/API syntax only, no Linux code generation/linking |
| `git diff --check` | 0 | No whitespace errors in tracked changes |

Exact command arrays and exit codes: `build/rk3588-port/commands.json`.
Corresponding output: `build/rk3588-port/{configure-macos,build-macos,perceptron-compile,mpp-syntax,diff-check}.log`.
The linked CLI was inspected as Mach-O 64-bit arm64, not executed.

The MPP syntax invocation uses the header snapshots already present at
`../rm_vision/.superpowers/sdd/rk3588-plan/deps/{mpp,librga}`. The MPP snapshot
has no independent Git metadata, so this compilation record does not certify its
commit identity. Use the pinned sources in `rk3588-camera.md` for the Linux build.

The Perceptron compile reports an existing warning: `auto_aim::YOLOBase` has virtual
methods but no virtual destructor. This port does not modify the inference API.

## Not completed in this environment

- Linux V4L2 source compilation and Linux ARM64 MPP/RGA compilation/linking.
- Full Tongji/sentry compilation and linking with its inference, ROS and SDK dependencies.
- Dynamic library loading or any executable/test/camera/performance run.

No Linux ARM64 compiler/sysroot was found; Docker daemon was unavailable
(`~/.docker/run/docker.sock` absent). No container was started or system service
changed. macOS artifacts are not a substitute for Linux linking.

## Review disposition

A read-only review found a plain/keyword CMake linking signature mismatch with
Humble `ament_target_dependencies`. The port now preserves the original `io`
plain linking signature. Review also identified the legacy OpenCV backend's
uncancellable read; its limitation is documented, while the new V4L2 path uses
bounded polling and the Perceptron consumer uses timed reads. No tests were run,
as requested for this phase.
