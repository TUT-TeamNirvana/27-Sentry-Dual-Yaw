# MindVision camera backend

`camera_name: mindvision` uses the synchronous implementation adapted from
MindVision Linux SDK 2.1.0.49(202602041120), `demo/OpenCv/main.cpp`.
The former worker/daemon/USB-reset implementation has been replaced.
SDK source URL, package SHA256 and both library hashes: SDK_PROVENANCE.json.
Vendor headers and Linux ARM64/x86_64 libraries are bundled together; CMake links
the architecture-specific library file explicitly. No system SDK installation is
required. The x86_64 library is supplied but has not been tested on this board.

Required camera configuration (example: configs/camera.yaml):

```yaml
camera_name: mindvision
serial: "041062620116"
exposure_ms: 2
gamma: 0.5
frame_speed: 1
grab_timeout_ms: 100
```

YAML is the single source of these settings; there is no implicit serial or
missing-parameter fallback. `vid_pid` is no longer used for MindVision because
this backend does not reset USB devices. Speed indices are camera-specific;
this SUA133GC reports 0 Low, 1 Normal, 2 High. Existing device resolution is read
and preserved; runtime frames use the SDK header dimensions. Exposure values in
uav.yaml and example.yaml were preserved during configuration migration.

`io::Camera` and its read(Mat&, steady_clock::time_point&) interface are unchanged.
Direct construction of the implementation now takes YAML::Node, not the former
(exposure, gamma, vid_pid) constructor. No remaining repository caller uses the
old implementation constructor. read() synchronously acquires, processes and
releases one frame. Returned BGR Mat storage is independently owned. The host
timestamp is taken after SDK dequeue and before image processing; it excludes
exposure/USB wait and must not be described as full control latency.

Errors propagate with SDK operation and status; there is no automatic retry,
reset or software fallback. read() blocks its calling thread for the configured
SDK wait plus processing/release. Consumers must handle errors and assess their
own callback/control timing; this change does not validate the full control loop.

The serial-specific `/dev/mindvision_camera` udev alias identifies the USB device,
not a V4L2 video stream. SDK selection uses the YAML serial, not opening that
symlink. See deploy/udev/70-sp-vision-mindvision.rules.

Native production-io build and default-config hardware evidence are recorded in
`test_results/mindvision_replace_2026-11-13/`. Previous comparative experiment
results remain historical snapshots and are not rewritten to match this change.
