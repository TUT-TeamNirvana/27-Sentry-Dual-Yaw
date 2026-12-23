# libuvc adapter compilation — 2026-11-13

Base: `160e6bb` on `feat/rk3588-usb-decode`.
Scope follows the user's latest instruction: connect camera code only; preserve
Tongji's architecture and main logic. The broader direction/handoff redesign
was not implemented. No runtime test or camera/model/gimbal operation was run.

## Results

| Compilation action | Exit | Evidence/limit |
| --- | --- | --- |
| Configure camera-only Release on macOS ARM64 | 0 | OpenCV 4.11.0, yaml-cpp 0.8.0 |
| Build `sp_usb_camera`, `usb_capture_cli` | 0 | Static library and Mach-O executable linked, disabled-libuvc stub included |
| Configure/build local libuvc snapshot, JPEG/examples/tests disabled | 0 | `libuvc.a` for macOS, libusb 1.0.30 |
| Compile real `uvc_capture.cpp` with `-Wall -Wextra` | 0 | ARM64 object, not only syntax |
| Link real adapter + camera objects + libuvc/libusb/OpenCV/yaml-cpp | 0 | `usb_capture_libuvc_linkcheck`, not executed |
| Compile unchanged Perceptron against updated camera header | 0 | ARM64 object; existing YOLOBase non-virtual destructor warning |
| `git diff --check` | 0 | Tracked diff whitespace check |

Compiler: AppleClang 21.0.0. C++ dependencies are from
`/opt/anaconda3/envs/ros2_humble`; no ROS initialization or execution was involved.
The real-adapter link check intentionally omits `uvc_unavailable.cpp.o` and links
`uvc_capture.o` instead. It checks the adapter's symbols, not Linux driver access.
The production CMake option remains Linux-only.

Exact commands and exit codes: ignored
`build/rk3588-port/libuvc-adapter-commands.json` and
`build/rk3588-port/libuvc-link-command.json`. Compile/link output uses matching
`*.log` files there. The libuvc header/static build was generated under ignored
`build/libuvc-adapter-headers`; its source was the already archived experiment
snapshot solely for this local compile check. Production CMake fetches the pinned
upstream dependency or uses an explicit source checkout; it never references
`test_results`.

## Integration boundaries

- Only `src/sentry_multithread.cpp` camera construction changes: the same video0,
  video2, video4, video6 references are obtained from a hardware resource owner.
- No changes to `tasks/`, CBoard, command messages or the sentry control loop.
- Original role strings and linear direction calculation remain in use. The new
  configuration intentionally requires filling the unconfirmed role mapping.
- Partial-startup exception safety was reviewed; ownership is acquired before
  inserting camera objects into the vector. Streams are stopped as a group
  before any driver can be rebound.

## Not claimed

The new Linux CMake libuvc/MPP configuration, Linux ARM64 code generation/linking,
full sentry build (OpenVINO/ROS/sp_msgs/industrial SDK), actual device operation,
USB throughput, driver restoration, memory stability, and real direction/handoff
accuracy have not been verified for this integrated adapter. Previously committed
experimental board results do not establish those properties of the new code.
