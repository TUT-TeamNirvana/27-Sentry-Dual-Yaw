# Direct MPP packed-color output check

Tested installed Rockchip MPP 1.3.9 on RK3588 using one saved 1600x1300
camera JPEG, with no RGA linkage in the probe. This tests the installed library
and device, not merely enum declarations or upstream source.

- BGR888 (65543): MPP_DEC_SET_OUTPUT_FORMAT returns -6 (MPP_ERR_VALUE).
- RGB888 (65542): control succeeds, hardware decoding returns RGB888,
  1600x1300, horizontal byte stride 4800, vertical stride 1312, no error/discard.
- BGRA8888 (65548): control returns -6.
- Raw RGB compared as BGR and after channel swap: see summary.json.
- RGB trace contains MPP device ioctls and no /dev/rga opens.

Conclusion: direct BGR888 is rejected by this installed MPP configuration.
Direct RGB888 is hardware verified for this JPEG; BGR still needs R/B exchange.
The earlier statement that MPP could only output YUV was too broad.
Replacing MPP-YUV + RGA with MPP-RGB + channel swap requires separate performance
and multi-camera validation; this check does not establish a speed benefit.
Production decoder sources and camera configuration were not changed.

Commands and exits: runs.json. Build:

```sh
g++ -O2 -std=c++17 -I/usr/include/rockchip \
  test_results/mpp_direct_bgr_check/probe.cpp \
  $(pkg-config --cflags --libs opencv4 rockchip_mpp) \
  -o build/camera-libuvc-linux/mpp_format_probe
```

Upstream implementation (reference only; not assumed identical to installed binary):
https://github.com/rockchip-linux/mpp/blob/develop/mpp/hal/vpu/jpegd/hal_jpegd_rkv.c
In setup_output_fmt, the packed 24-bit RGB branch explicitly accepts RGB888.

Output .raw preserves the deliberately oversized output buffer including padding;
visible image dimensions and byte stride must be used to interpret it.
