# MindVision official C++ acquisition spike

User authorized an integration attempt using actual manufacturer C++ source.
Source: official Linux SDK 2.1.0.49(202602041120), demo/OpenCv/main.cpp;
archive SHA256 246d374dc7f91a8fa7120ceced020680a2b249bbfcf2d974d4e0ed0c04cc6313.
Keep the old backend and all existing pending changes. Add only a synchronous
CameraBase adapter, factory selection, CMake source entry and explicit YAML.
No retry, worker, queue, fallback, inference, serial or control changes.

1. Prove the old factory rejects the new selector without touching hardware.
2. Implement checked init/enumeration-by-serial/play/get/process/release/uninit.
   Retain BGR owned by returned Mat, frame-head dimensions and host dequeue stamp.
3. Compile the adapter/factory/harness with old and official ARM64 SDK separately.
4. Record same-settings 100ms comparison first; 1000ms official-example timeout
   is a separately labelled mitigation trial if required, not a root-cause fix.
5. Hardware-test bounded runs, preserve failures and successful samples/CSV,
   verify cleanup, SDK loaded path and udev serial, state limitations.
