# libuvc camera adapter — code integration only

The four-camera 1600x1300/10-FPS experiments at baseline `160e6bb` demonstrated
MPP/RGA decoding through userspace UVC small endpoints. This change integrates
that capture method behind `io::USBCamera`; it does not redesign Tongji's detector,
Perceptron, Decider, Tracker, direction mapping, Aimer, Shooter or communication.
No calibration or distortion correction is added.

## Pipeline and interfaces

```
libuvc callback -> latest JPEG slot -> capture worker -> latest pending JPEG
    -> existing Decoder (MPP/RGA BGR or software) -> latest BGR -> read_frame()
```

The callback only checks JPEG markers/size/geometry, copies the compressed data
and records its sequence/time. It does not decode or run inference. Each slot is
bounded to one frame and overwrites old work. `Frame` keeps its existing ownership
and timestamp API. `read(Mat&, timestamp)` and `read()` remain copy-based wrappers;
`read_frame()` retains the DMA lease without a full BGR copy. Keep the entire Frame
alive while consuming BGR. Pixel data is a read-only input.

There are independent libuvc and libusb contexts per camera; libuvc's context
runs the stream, while the extra libusb context records/restores device driver
bindings. Neither code nor dependency lookup points into `test_results`.

`USBCameraGroup` is a hardware resource owner, not a vision manager. It prepares
all requested cameras before starting streams. On exit/start failure it first
requests all workers to stop, then stops every stream before any interface can
be released/rebound, then joins workers and frees decoders/interfaces. It checks
restoration of the original control/stream driver bindings and reports failures.
Standalone USBCamera constructors remain valid for single-camera callers.

The sole change in `src/sentry_multithread.cpp` is to obtain the same four camera
references from this owner. The Perceptron constructor arguments and all existing
perception, selection, targeting and firing logic remain unchanged. Camera-layer
failure reporting is unchanged (`read_frame` error and `error()`); no group-wide
vision failover/reconnect policy was introduced.

## Configuration

Merge the `usb_cameras` section in `configs/usb_libuvc.yaml` into the sentry YAML.
Keep all existing detection, direction, tracker, navigation and CAN parameters.
The template is not a complete sentry configuration.

New explicit fields:

- `capture_backend: libuvc` (alternatives: `v4l2`, `opencv`).
- `decoder_backend: mpp` (alternative: `software`; not valid for OpenCV capture).
- `usb_port: "1-1.2.1"`: full physical USB bus/port chain, resolved at open time.
- `payload: 512` (or 768), in bytes per high-speed microframe opportunity.

Old `backend: opencv/software/mpp` configurations are still interpreted as before.
Do not mix the old field with the two new backend fields. Defaults retain the
original OpenCV behavior; the new hardware path requires explicit selection.

Defaults follow the experiment: 1600x1300, 10 FPS, 3 BGR pool slots, 8 MiB JPEG
capacity, 100-ms decoder deadline and 200-ms frame freshness. No new image resize
is applied. The adapter requires integer FPS and checks the selected descriptor
geometry/frame interval. It logs Probe payload, raw Commit payload readback,
actual alternate setting and endpoint capacity. Actual endpoint capacity must
match 512/768; firmware readback is not required to echo the smaller value, just
as in the experiment. Equal endpoint capacity does not imply equal JPEG byte rate.

`usb_port` values in the template are from the test board. The association with
physical front/left/rear/right is unknown, so `role` intentionally contains a
placeholder and fails early until explicitly filled. The role remains the original
`device_name` string passed to Tongji's existing direction calculation. That code
has left/right/else mapping, not four new calibrated directions: this adapter
alone does not establish four-direction guidance correctness. This is intentionally
left unchanged by the user's instruction to only connect the camera code.

libuvc preserves current exposure/gamma/gain; these fields must be absent or -1.
There is no implicit conversion of the old V4L2/OpenCV control units. Configure
camera controls independently before streaming when needed.

Timestamps are converted from libuvc's complete-JPEG CLOCK_MONOTONIC time into
steady_clock using an observed offset. They exclude earlier exposure and USB
transfer; this phase does not change the original aiming delay compensation.
A stream without a callback for 3 seconds reports an error through the capture
worker. MPP faults remain explicit; there is no software fallback.

## Linux build (not executed on hardware in this change)

Use CMake 3.21 or newer. Provide OpenCV, yaml-cpp, libusb development files, and working MPP/RGA userspace
libraries/headers. The default libuvc source is pinned to
`f1434af4b7040988de716b8b95f85d4d58c0219f`; CMake fetches it into the build tree.
For an offline build supply a checkout via `SP_CAMERA_LIBUVC_SOURCE_DIR`.

```sh
cmake -S . -B build/camera-linux-uvc \
  -DSP_CAMERA_ONLY=ON -DSP_CAMERA_ENABLE_LIBUVC=ON \
  -DSP_CAMERA_ENABLE_MPP=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/camera-linux-uvc -j4
```

When using the tested vendor MPP pkg-config file, if its Cflags omit the Rockchip
header directory, add `-DCMAKE_CXX_FLAGS=-I/usr/include/rockchip` to configuration.
Use the actual target library versions; do not substitute the macOS libraries.
libuvc's own JPEG decoder, examples and tests are not built; JPEG processing
remains in the existing Decoder implementation.

For the full existing sentry build omit `SP_CAMERA_ONLY`. Its original OpenVINO,
SDK, ROS and sp_msgs dependencies still apply and are outside this change.
The new backend CMake option is Linux-only. Access permissions for the USB device
and MPP/RGA devices are a deployment prerequisite; no root-running requirement,
udev changes or kernel patches are added by this code.

## Compilation evidence and remaining checks

Local artifacts/logs are under ignored `build/rk3588-port/`. See the companion
`libuvc-camera-build.md` for exact commands and limits. No capture executable, camera, model or cloud action was run. Long-term RSS growth, high-complexity small-endpoint
streaming, driver restoration on the real board, frame queue replacement under
inference load and original direction correctness remain unverified for this
new adapter. Earlier experimental hardware results apply to the experiment,
not automatically to this production integration.
