# USB3 retry 01

Same serial 041062620116, same USB3 path 6-1, speed 5000 Mbit/s,
device number 3. Config, executable and updated MVSDK hashes match the previous
attempt. No application code, exposure, speed mode or timeout was changed.

Failed again during U3V control initialization: internal BulkIn -7 and checked
CameraSetTriggerMode -52 (CAMERA_STATUS_U3V_CONTROL_ERROR). Natural process exit
1 after about 10.93 seconds. No valid image capture or measurable FPS. The
requested 120-second measurement was not reached. No reset/reconnect/fallback
was introduced. The unchanged device number provides no evidence of a new
physical power-cycle between these two software attempts.

Original run.log, exit.json, kernel snapshots, USB topology, udev identity,
permissions and process maps are preserved. No diagnosis of electrical damage
can be made from this result alone.
