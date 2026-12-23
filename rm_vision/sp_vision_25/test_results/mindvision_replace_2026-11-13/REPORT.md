# Default MindVision replacement — 2026-11-13

## Changed

The existing `camera_name: mindvision` now creates the synchronous official-demo
adapter in io/mindvision/mindvision.cpp. The former background capture, daemon,
USB reset and automatic reconnect implementation is removed from the default
implementation rather than silently retained as a fallback. CameraBase/read()
remains unchanged; direct implementation construction now takes YAML::Node.

Vendor CameraApi/CameraDefine/CameraStatus headers and ARM64/x86_64 libraries
were replaced as a matched set from the official Linux SDK package. ARM64 runtime
version was checked with CameraSdkGetVersionString: 2.1.0.49. SDK_PROVENANCE.json
records the public manufacturer download page, archive hash and bundled file
hashes. No system installation or kernel configuration was changed. Old SDK
files are retained only in ignored build/mindvision-sdk-previous for recovery.

Production io CMake links the architecture-specific MVSDK file explicitly.
Existing configs/camera.yaml, configs/uav.yaml and configs/example.yaml now supply
serial, frame_speed and grab_timeout_ms instead of the old reset-only vid_pid.
Each file keeps its existing exposure and gamma. The earlier experimental
mindvision_official YAML now also selects the canonical mindvision backend.
Serial selection uses SDK enumeration; /dev/mindvision_camera still identifies
the USB device and is not a V4L2 stream path. No inference/communication/control
behavior was changed or started by these tests.

## Verification

The native CMake camera check configures the real io CMake target and obtains its
actual explicit MVSDK link dependency, then compiles camera.cpp, mindvision.cpp
and the referenced HikRobot factory implementation into a camera-only executable.
It does not stub the SDK or substitute a different factory. It uses a byte-identical
copy of the default configs/camera.yaml. Actual process maps resolve MVSDK to
io/mindvision/lib/arm64/libMVSDK.so, not the earlier experimental build directory.
The bundled headers and both architecture libraries are byte-identical to the
manufacturer archive. x86_64 hardware is not available and was not tested.

Current hardware: SUA133GC, serial 041062620116, USB2 480 Mbit/s, 1280x1024.
Default requested exposure 2 ms reads back as approximately 1994.64 us;
frame-speed index 1, get-buffer timeout 100 ms. No timeout increase or retry.
Each test runs 10 seconds warmup + 120 seconds formal interval [10,130).

| Check | SDK call trace enabled | SDK call trace disabled |
|---|---:|---:|
| Formal BGR frames | 3783 | 3809 |
| BGR FPS | 31.525 | 31.742 |
| p95 host-dequeue-to-consumer age, ms | 2.314 | 2.234 |
| Maximum age, ms | 951.015 | 3.668 |
| Natural exit / CameraUnInit | 0 / 0 | 0 / 0 |

The traced run recorded 4098 successful get/process/release cycles,
all status 0. The untraced run produced 4127 BGR frames and exited
normally; every SDK status is checked by the implementation. No SDK fallback,
reconnect or USB reset occurred. Raw frames CSV, sample PNG, logs, maps and
resource samples are retained. Kernel logs show no new USB errors; unrelated
AppArmor/snap status events in the second run are preserved, not filtered away.

A 951 ms long tail occurred in the traced run between ImageProcess return and
release-call entry, outside the measured SDK processing duration. The wrappers
write SDK logs in that interval. With SDK call logging disabled it did not recur
(maximum observed 3.668 ms), consistent with instrumentation I/O or scheduling
interference. Causality has not been proven; the original outlier is retained
and is not silently removed from statistics. Age starts after SDK dequeue and
excludes earlier exposure/transport, so it is not full sensor-to-control latency.

## Build boundary and remaining risks

Camera target build and real acquisition passed. Full io target compilation was
also attempted and is blocked by untouched io/dm_imu/dm_imu.cpp:49 using usleep
without its declaration. This unrelated source was not modified or bypassed to
claim full-io success. Exact failed logs are build_final.log; camera-only link
and success commands are build_camera_commands.json. The earliest harness-only
configuration errors are also preserved in the build logs.

USB3 with the replacement, 30-minute endurance, full ROS/inference/control builds,
all resolutions/software-zoom modes and unplug behavior remain unverified.
Synchronous read() blocks its caller for SDK wait plus processing/release;
application-level callback/control timing must be evaluated separately. This
replacement is a tested alternative for the current hardware/configuration,
not proof that the old intermittent failure root cause has been eliminated.

No commit or push was performed for this replacement.
