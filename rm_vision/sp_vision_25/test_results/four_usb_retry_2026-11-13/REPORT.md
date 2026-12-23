# Four USB camera retry — 2026-11-13

Live integrated USBCameraGroup -> libuvc -> MPP -> RGA BGR, one process. No aiming, inference, navigation or serial communication was started. Four DECXIN UVC cameras are now at 5-1.1 through 5-1.4 and share the physical 480 Mbit/s USB2 hub upstream 5-1. Its USB3 companion hub on bus6 does not turn these USB2 cameras into SuperSpeed devices. Existing production YAML and udev numbering rules were not overwritten; the test config is a copy with current ports and neutral test_port labels. Physical front/left/rear/right and prior individual-unit numbering across port changes remain unconfirmed.

1600x1300 MJPEG, 10 FPS each, host payload512. Startup logs verify actual alternate1 / 512 bytes per microframe on all four. Firmware Probe/Commit reads3072; actual endpoint selection was checked separately. Equal endpoint reservation does not mean equal JPEG byte bandwidth. No compressed bytes measurement was added in this retry, so no net-upload fairness claim is made.

10-second warmup, formal host interval [10,130) of 120 seconds. Same-process sequential consumer calls read_frame for each camera; whole Frame/owner retained while reading DMA-backed BGR. No unbounded metric queue: each camera has a fixed 2000-row cap, and CSV writes occur after acquisition. Samples were saved during warmup.

| USB port | Formal BGR frames | FPS | Sequence gaps | p95 host-JPEG-complete-to-consumer ms |
|---|---:|---:|---:|---:|
| 5-1.1 | 1200 | 10.00 | 0 | 6.491 |
| 5-1.2 | 1200 | 10.00 | 0 | 6.353 |
| 5-1.3 | 1200 | 10.00 | 0 | 83.922 |
| 5-1.4 | 1200 | 10.00 | 0 | 66.819 |

Natural capture exit 0, explicit group stop 573.852 ms. All eight original control/stream interface driver bindings restored and verified. Sampled process CPU 25.66% (100%=one core; samples elapsed11-129s). RSS 73.49-96.44 MiB; no long-run memory stability claim.

Camera3/4 ages are higher than camera1/2. This includes waiting for a sequential consumer to visit each latest-output slot and is not pure JPEG decode/RGA duration. Stream phases, consumer scheduling and decode contribution are not isolated here. Timestamps start at host complete-JPEG time and exclude exposure and preceding USB transmission. No sequence gaps among received formal BGR frames does not prove zero USB packet loss.

Kernel shutdown records UVC rebinds and usbfs warnings that interface0 was not claimed before use. These logs are retained, not hidden; no capture exception occurred and final driver bindings match the originals. This does not establish that every close-path operation is warning-free. Sample PNGs, per-frame CSV, USB topology, exact commands/exits and raw CPU/RSS/thermal/frequency samples are preserved.

Native camera module source was unchanged. Build.json records test harness compilation linked against the existing production camera archive; hardware negotiation and BGR frames establish actual operation, beyond compilation. Tests requiring direct libusb access ran under sudo because current USB nodes are root-owned; permanent device permissions were not changed.

Not verified: 30-minute stability, physical unplug fault injection, maximum FPS, JPEG byte-rate fairness, production detector/control integration, exact cause of inter-camera consumer age differences. Existing camera1-4 udev rules bind an earlier physical controller/hub path; they do not currently identify these new hub ports. This test uses explicit current USB paths and does not silently renumber camera units.
