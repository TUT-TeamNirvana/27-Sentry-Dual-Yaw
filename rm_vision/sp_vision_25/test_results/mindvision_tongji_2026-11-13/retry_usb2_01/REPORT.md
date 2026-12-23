# MindVision retry on USB 2.0

Same camera serial 041062620116, original Tongji io::Camera -> MindVision ->
MVSDK, same binary, exposure 2 ms, gamma 0.5, continuous mode and speed index 1.
Current USB path 3-1 at 480 Mbit/s (prior test: 6-1 at 5000 Mbit/s).
udev alias automatically changed to /dev/bus/usb/003/002, matching serial.

Failed before first successful image: CameraGetImageBuffer timeout 100 ms,
returned -12 after 100.277 ms. Official log reports Camera dropped 0.101 seconds
after opened. External observer stopped process on first error (SIGTERM -15).
No measured FPS is available; do not report this as a valid 0-FPS measurement.
No production change, timeout increase, exposure tuning, or software fallback.
A 120-second measurement and normal shutdown were not completed.

Raw SDK calls, original log, kernel snapshots, topology, permissions, command
and exact exit reason are retained. This failure on USB 2.0 does not prove USB
3.0 port damage; camera/SDK/startup/host interaction root cause remains unknown.
