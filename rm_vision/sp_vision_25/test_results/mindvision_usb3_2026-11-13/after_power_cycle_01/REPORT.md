# USB3 test after confirmed reconnect

The same camera serial 041062620116 was disconnected and reconnected to USB
path 6-1. Kernel events confirm device number 3 removed, new SuperSpeed device
number 4 added. /dev/mindvision_camera followed to /dev/bus/usb/006/004.
The link again negotiated 5000 Mbit/s. Program, configuration and SDK hashes
match the earlier USB3 trials. No exposure/speed/timeout change was introduced.

Initialization still failed: repeated internal BulkIn -7 logs and checked
CameraSetTriggerMode returned -52 (CAMERA_STATUS_U3V_CONTROL_ERROR).
Natural exit code 1 after ~10.50 seconds. No valid capture interval or FPS.
The external reconnect did not restore operation in this trial; neither USB3
payload rate nor electrical integrity can be inferred from link enumeration.

Raw logs, exit, process maps, USB/udev identity and kernel snapshots retained.
This third failed attempt does not isolate cable, supply, controller, camera
or SDK compatibility. Do not repeat identical reconnects and label recovery
as a root-cause fix. A separate single-variable hardware/SDK control would be
needed for further diagnosis; no permanent system settings were modified here.
