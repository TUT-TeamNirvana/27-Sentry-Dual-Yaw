# USB3 verification of default MindVision replacement — 2026-11-13

## Result

USB negotiation verified at 5000 Mbit/s (SuperSpeed). Sustained image transfer
and FPS were **not verified**: initialization failed before valid image capture.
Do not equate link signaling rate with payload bandwidth or report a valid 0 FPS.

Same SUA133GC serial 041062620116, USB path 6-1, /dev/mindvision_camera points to
/dev/bus/usb/006/003. Initial and final sysfs/lsusb show 5000 Mbit/s. The udev
serial mapping follows the port change from the prior USB2 test correctly.

Same production default binary/config as the prior USB2 pass: SDK 2.1.0.49,
1280x1024, exposure request 2 ms, gamma 0.5, Normal index1, 100 ms timeout.
Actual MVSDK path in process maps is the updated repository ARM64 library.

SDK initialization printed repeated U3V control BulkIn error -7 while setting
pixel format, strobe/flip/exposure and acquisition/trigger registers. The checked
CameraSetTriggerMode call returned -52, CAMERA_STATUS_U3V_CONTROL_ERROR, and the
application exited naturally with code 1 after ~10.84 seconds. No retry, USB reset,
parameter reduction or fallback was introduced. The producer never reached a
valid BGR frame. Internal BulkIn -7 is preserved verbatim; it is not interpreted
as the SDK's unrelated parameter-out-of-bound enum -7.

No new kernel messages during the test, and the camera remained enumerated at
5000 Mbit/s afterward. This does not prove USB electrical integrity or identify
whether the underlying failure is device state, cable/power, controller behavior
or SDK compatibility. USB2 had passed 120-second formal BGR capture at 31.74 FPS,
but that does not establish USB3 reliability or pin the fault on the port alone.

## Evidence

- provenance.json: binary/config/SDK hashes and actual link identification.
- default_usb3/: exact run command, original SDK logs, natural exit code,
  empty-frame CSV header, USB topology, permissions, actual library mappings,
  resource samples, before/after kernel snapshots.
- summary.json: machine-readable result and explicit unavailable FPS.

The requested warmup+120-second test could not run because initialization failed;
there is no measured USB3 image payload bandwidth. Camera software, exposure,
speed mode, timeout and permanent system settings were not changed for this test.
