# MindVision official C++ flow integrated into Tongji

## Source and changes

Manufacturer source: Linux SDK 2.1.0.49(202602041120), demo/OpenCv/main.cpp, downloaded from the public file listed in https://www.mindvision.ltd/en/Service-Support/Software-Download.html . Package origin and SHA256: origin.json. SDK archive, libraries and unmodified demo are kept under ignored build/mindvision-official-sdk; no install script or system SDK replacement was performed.

New selectable backend: io::Camera -> io::MindVisionOfficial -> MVSDK. The original mindvision backend remains available. The adapter follows the synchronous get/process/release sequence; native OpenCV Mat storage owns each returned BGR frame, actual frame dimensions come from SDK frame headers. It selects the configured serial, validates SDK statuses and releases buffers on error, with CameraUnInit on constructor failure or shutdown. No added thread, queue, reconnect, retry or fallback. The independent harness does not start inference, robot control or serial communication.

Configuration: configs/mindvision_official.yaml; camera_name=mindvision_official, serial=041062620116, exposure_ms=2, gamma=0.5, frame_speed=1 (Normal), grab_timeout_ms=100. Current camera mode 1280x1024 is read from the device, not changed silently. The original configs/camera.yaml and original MindVision implementation are unchanged. Missing required configuration fails. Host timestamp is recorded immediately after SDK dequeue, before image processing; it is not the exposure timestamp.

## Real hardware results

Same SUA133GC at USB path 3-1, negotiated 480 Mbit/s, with /dev/mindvision_camera mapping to its serial. Each group recorded ~130 seconds: 10-second warmup plus formal host interval [10,130). The same 100 ms get-buffer timeout is retained; no timeout increase was needed. Both processes exited naturally with code 0 and CameraUnInit status 0. All get/process/release calls in their traces returned 0.

| SDK | Formal BGR frames /120s | BGR FPS | Mean ImageProcess ms | p95 host-dequeue-to-consumer ms |
|---|---:|---:|---:|---:|
| 2.1.0.37 (repository) | 3528 | 29.400 | 16.531 | 23.294 |
| 2.1.0.49 (official package) | 3811 | 31.758 | 1.572 | 2.312 |

The newly downloaded library emits enumeration messages about unavailable CXP/MS-device transports; these warnings are retained in the log. They did not prevent the selected USB camera from completing the tests. SDK_versions.json uses CameraSdkGetVersionString and hashes actual library files. Each process_maps.txt proves the library loaded; neither path silently fell back to another SDK.

## Interpretation and limitations

Resource sampling over the common monitor interval (16-129 seconds after launch) found approximately 60.37% process CPU with the old SDK and 95.05% with the new SDK, where 100% is one core. Startup durations differ, so this is a sampled comparison, not exact full-formal CPU accounting. Faster ImageProcess does not imply lower total CPU; SDK background work is included in process samples. CPU-thread/governor tuning was not changed.

The new synchronous backend passed two short hardware tests on the current USB 2.0 connection, while prior runs through the unchanged original backend failed. This is a working alternative for this tested condition, not a proven root-cause fix. Multiple details differ from the original wrapper (synchronous reads, no worker/queue/daemon, SDK-specified sequence, checked calls), so the specific cause of prior intermittent timeouts is not isolated. New SDK speed benefits were measured on this scene/configuration, not a broad benchmark. Input USB speed was not changed between these two new-backend tests.

USB 3.0 has not been retested with this adapter; 30-minute stability, inference/ROS integration, maximum FPS, all image presets/software zoom configurations, scene accuracy, device removal and sensor-to-control latency remain unverified. The normal io CMake target still links the repository SDK 2.1.0.37; the 2.1.0.49 trial has its own executable and rpath and does not automatically replace production SDK dependencies. Full-project OpenVINO/ROS build was not performed; the modified factory and camera implementation were compiled and linked in native isolated executables.

## Evidence and reproduction

- factory_before/: old factory rejected the new selector before integration, without touching hardware.
- build_old_sdk.json / build_new_sdk.json: exact native commands and exit codes.
- old_sdk_timeout100/ and new_sdk_timeout100/: configs, command, SDK timing/status CSV, BGR frames CSV, sample PNG, maps, CPU/RSS/temperature samples, kernel snapshots, normal exit evidence.
- summary.json: interval definition, rates, timing distributions and actual SDK paths.
- configs select the backend; no environment-dependent serial number or timeout is hardcoded into the adapter.

For a full Tongji application, use the values in configs/mindvision_official.yaml in its camera configuration. read() is now synchronous and can block the calling thread up to the configured SDK wait plus image processing and release; no ROS callback scheduling or control-loop safety is established by this independent acquisition test.

See build command JSON for the isolated executable. It accepts CONFIG_PATH OUTPUT_DIRECTORY DURATION_SECONDS; create a new output directory first. run_case.py provides bounded monitoring and refuses to overwrite an existing case directory. It uses the previous preserved measurement runner as a test dependency.
