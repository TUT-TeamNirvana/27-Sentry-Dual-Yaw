# MindVision via original Tongji camera path — 2026-11-13

## Result

**Hardware tested; original camera path did not pass sustained acquisition.**
The original `io::Camera -> io::MindVision -> repository ARM64 libMVSDK.so` was
compiled and run without starting inference, ROS, navigation or serial control.
A second run added linker wrappers recording SDK calls without changing their
arguments, statuses or return values. Production source remains unchanged.

- Camera: MindVision SUA133GC, SDK product MV-SUA133GC, USB f622:d132,
  serial 041062620116, USB path 6-1, negotiated 5000 Mbit/s.
- SDK enumerated exactly one device, maximum/current resolution 1280x1024.
- Config copy retains exposure 2 ms, gamma 0.5 and changes only the original
  mismatched reset ID f622:d13a to actual f622:d132.
- Original implementation explicitly sets continuous triggering and speed index
  1. The device reports index 1 as Normal (index 0 Low, index 2 High); the original
  comment calling index 1 low speed is inaccurate for this device.
- Requested 130 seconds: 10 seconds warmup plus 120 seconds measurement.
  Neither original-path run completed; no sustained camera/consumer FPS claimed.
- First run logged `Mindvision opened` then `Camera dropped` after 0.583 seconds.
  It saved a real 1280x1024 BGR sample before failure.
- Instrumented original run logged the same failure after 0.347 seconds.
  SDK trace: 19 successful get/process/release cycles, then get returned -12
  (CAMERA_STATUS_TIME_OUT) after 100.249 ms. All 19 ImageProcess and release
  calls returned success. ImageProcess mean 10.064 ms, maximum 39.237 ms.
- Both failed runs were stopped by the external monitor on the first fault;
  exit -15 is the deliberate SIGTERM, not a natural SDK exit code. The reason
  is retained in exit.json. No reset/reconnect success was treated as a pass.
- Consumer read can block forever, original daemon can retry/reset, and several
  original SDK setters/process statuses are unchecked. These existing limitations
  are recorded rather than silently changed. The monitor prevents a retry loop.
- Failed-run consumer CSV may contain only its header: buffered rows were lost
  at termination. This is not evidence of zero frames; sample.png and the
  instrumented SDK calls prove successful initial images. Do not report 0 FPS.

## Independent SDK control

After the first failure, a separate SDK-only same-settings control (no software
image processing, no Tongji queue/threads) completed 10 seconds:

- 1223 complete raw buffers, SDK receive FPS 122.574.
- No timeout/error, SDK total/capture 1224, lost 0.
- Readback speed 1, trigger 0, exposure 1994.64 us.
- This is raw SDK acquisition, not BGR consumer FPS or ROS publishing rate.

Both original-path runs had byte-identical before/after dmesg snapshots: no new
kernel USB faults were observed. This does not establish electrical integrity or
prove the camera/SDK/USB stack fault-free. Processing pressure is a hypothesis:
measured startup processing can exceed the raw frame interval, but causality has
not been isolated. No root-cause fix or permanent tuning is claimed.

## udev

Installed `/etc/udev/rules.d/70-sp-vision-mindvision.rules` from the repository
`deploy/udev/` copy, reloaded rules and triggered only USB device 6-1.
Verified `/dev/mindvision_camera -> bus/usb/006/002`, matching serial 041062620116.
Rule matches USB device VID/PID/serial, group video, mode 0660, TAG uaccess.
No changes to four-camera aliases. The real pi session includes group video;
actual SDK commands ran as pi, not root. The sandbox reports different groups
and hides USB device nodes, so real-device commands run outside that sandbox.

This alias identifies the USB device; the original SDK still selects through
enumeration. It is not a V4L2 path and cannot be supplied to OpenCV VideoCapture.
Multiple SDK-camera selection is not solved by creating the symlink. Reboot and
unplug/replug persistence have not been physically tested.

## Evidence and reproduction

Build commands and exit codes: build_commands.json, build_chain_final.json,
instrumented_build.json, sdk_diag_build.json. Native libraries resolve to the
repository ARM64 SDK; paths are preserved in process_maps.txt. No full-project
OpenVINO dependency was needed: camera.cpp, mindvision.cpp, HikRobot's referenced
factory object and logger.cpp were linked into an isolated harness. The HikRobot
factory branch was not selected and no HikRobot hardware was opened.

Configuration/hash/source provenance: camera.yaml, summary.json. Commands,
termination reasons, raw calls, PNG samples and kernel logs: official_run/ and
official_instrumented/. SDK control: sdk_same_settings.log and its exit record.
External runners refuse to overwrite prior run directories. Metrics storage is
bounded; detailed raw data is in files, not per-frame terminal messages.

Not verified: 120-second BGR stability, 30-minute endurance, ROS publish FPS,
maximum BGR throughput, root cause of intermittent timeout, natural error-path
shutdown, physical reconnect/reboot persistence, absolute sensor-to-control
latency. Original timestamps are host timestamps immediately after SDK dequeue;
consumer frame age excludes prior exposure and USB waiting.
