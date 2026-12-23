# CUADC USB camera source

Copied on 2026-10-21 from:

`/Users/gaoyuheng/Project/CUADC/2026cuadc/multi-rotor_reconnaissance_strike/src/usb_cam`

CUADC repository revision: `9ecf565c587841b67e1ca0484244df88a9547d6c`.
The source package identifies itself as usb_cam 0.8.1, derived from ros-drivers/usb_cam.
Original filenames, BSD notices, LICENSE, AUTHORS.md and tests are retained.
`CUADC_SOURCE_SHA256.json` records original source hashes before the local adaptations.
The CUADC repository was read only and was not changed.

## Local adaptations

- Retain mmap acquisition, zero-wait stale-buffer draining, V4L2 capture timestamps,
  camera controls, and strict capture-format checking.
- Remove configurable output dimensions from parameters_t, format_arguments_t,
  UsbCamNode and the decoder. Capture and published image dimensions remain equal.
  MJPEG2RGB may still convert color using swscale at identical dimensions; no video
  resampling or SWS_AREA path remains. std::vector::resize only allocates bytes.
- Exclude `config/cuadc_camera.yaml` and `config/cuadc_usb_camera_400x325.yaml`:
  they configure the CUADC camera's resized publication and its specific calibration.
  Do not apply CUADC intrinsics or its shared `/dev/cuadc_camera` alias to four new cameras.
- The raw MJPEG mode is consistently named `raw_mjpeg`, matching RAW_MJPEG in
  formats/mjpeg.hpp. The source node tested the different name `mjpeg`, which did
  not match the driver's format selection.
- Add raw_frame.hpp / UsbCam::get_raw_frame to preserve each V4L2 `bytesused` length.
  The source raw-image path copied a fixed uncompressed-size buffer; raw JPEG
  publication now copies exactly the returned compressed payload, without decoding.
- Refresh the monotonic-to-epoch clock relationship for every captured frame,
  rather than reuse the CUADC startup-only epoch offset after system clock steps.
  Raw mmap capture explicitly requires monotonic V4L2 timestamp flags.
- The integrated raw path requires mmap. The copied general RGB/YUV paths remain
  available at capture dimensions. Tests of the removed downscale API were replaced
  with capture-size assertions; the metadata consistency checks remain.
- Build uses the original ffmpeg rosdep dependency. Local cached rosdep resolution
  for Ubuntu Jammy expands it to ffmpeg, libavcodec-dev, libavformat-dev,
  libavutil-dev, and libswscale-dev.

## Use and verification

`rm_vision_bringup/launch/aux_usb_cameras.launch.py` launches four named driver
instances. `multicamera.launch.py hardware:=true` also connects those instances
with rm_search's `input_backend=usb_cam`. Devices, capture resolution and FPS come
from the existing `/search_front`, `/search_left`, `/search_rear`, `/search_right`
sections in multicamera.yaml. No resize parameters or camera-specific calibration
are passed. All four drivers stream continuously; rm_search discards compressed
frames while TRACKING and only decodes fresh SEARCH frames.

Portable checks cover byte-length preservation, latest-frame replacement and
clearing, enable-generation gates, and four independent full-resolution launch
configurations. Linux/ROS compilation, JPEG image replay, and camera operation
remain unverified on the macOS host.
