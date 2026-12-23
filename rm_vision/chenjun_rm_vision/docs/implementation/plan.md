# Multi-camera search implementation plan

Spec: ../../../HANDOFF.md (the authoritative copy is one directory above this repository).
Execution authorized by user on 2026-10-16. Implement inline using executing-plans/TDD.

## Constraints
RK3588S / Ubuntu 22.04 / ROS Humble. Four V4L2 MJPEG cameras. Single-frame 2D armor detection only. No PnP on auxiliaries, no stitching or identity fusion, no reconnect or degradation. One manager and serial outlet. Auxiliary streams drain while decoding is paused. Configurable ID priorities, shortest turn for ties, held handoff candidate, default 2 s handoff timeout. Main-camera stable ID and direction confirmation before TRACKING. Continuous loss measured from the last real observation, default 0.3 s. Base-relative SEARCH yaw, fixed configurable pitch, radians, left positive. SEARCH invalid must clear the old command. Protocol v2 is experimental until firmware agrees.

## Tasks and interfaces
1. Pin all five upstream dependencies as submodules. Preserve original bringup. Work on feat/multicamera-search. Validate SHAs and clean baseline. No ROS baseline tests exist on this macOS host.
2. Add rm_vision_interfaces messages and rm_vision_manager pure Python core + ROS adapter. Candidate(id,yaw,stamp,camera); Observation(candidate token, matched, stable, last match, target); Feedback(base-relative gimbal yaw). Write unittest cases first for ranking, wrap, stale inputs, candidate lock, wrong-ID/direction/stale handoff, TEMP_LOST, 0.3 s loss, time reversal, and restart. Run `python3 -m unittest discover -s tests -v` red then green.
3. Add rm_search Linux V4L2 MJPEG acquisition and 2D Detector reuse. Latest-frame policy and generation barrier reject old frames across pause/resume. Write portable C++ policy tests first, run clang++ red then green. Real decoding tests and acquisition require Linux cameras.
4. Patch pinned rm_auto_aim tracker with optional managed mode, candidate filtering in base_link at image time, per-candidate reset, real observation status and target in one message. Use reproducible idempotent patch application; original unmanaged path remains available. Add handoff C++ policy tests before integration. ROS compilation remains a separate gate.
5. Add versioned CRC16 framed protocol codec and one serial node, simulated firmware feedback and replay. Explicit mode/valid/sequence and distinct SEARCH/TRACKING payloads, ACK/base-relative gimbal angles, color/reset/odom gimbal pose. Test wire vectors, CRC/length/mode validation, incremental framing, and timeout with unittest first.
6. Add opt-in multi-camera and no-hardware launch/config, reproducible workspace build instructions, protocol contract and verification report. Integrate Docker with local sources. Run all portable tests, Python compilation, XML parsing, patch reversibility and diff checks. Fresh final code review and one correction pass.

## Review focus
- Delayed/stale DDS messages and candidate token races must not resurrect an expired target.
- Stop/resume must not decode MJPEG queued during TRACKING.
- At angle wrap boundaries the turn and handoff direction must remain consistent.
- TRACKING prediction may continue briefly but loss is measured from actual matched images.
- V2 framing and feedback must remain isolated from the old firmware protocol.

## Current validation boundary
No ROS, colcon, camera SDK or Linux V4L2 hardware on this host. Never report portable simulation as ROS integration/hardware success.
