# SDD ledger — plan: docs/implementation/plan.md
Spec: ../HANDOFF.md, read in this session.
Ruling: work in the fresh checkout on a dedicated feature branch — user authorized implementation here, avoiding another checkout and preserving main — isolation is by branch, not a linked worktree.
Ruling: use pinned upstream submodules plus a checked-in idempotent patch for tracker extensions — reproducible without publishing a fork — patch application must precede colcon build.
Ruling: portable core tests use Python unittest and standalone C++ assertions — no ROS toolchain available — ROS compilation and hardware remain unverified.
Pre-flight: Task 2 message schema is consumed by Tasks 3–6; token and timestamp meanings must match. Task 4 publishes target and match status atomically. Task 5 consumes only manager commands; original serial driver is excluded from multi-camera launch.
Task 1: complete — five submodule revisions fetched; original source checkout initially clean at 2ead8d0. No ROS baseline can run on host.
Task 2 core: 11 unittest cases observed missing-module RED then all GREEN. ROS interfaces and adapter authored; adapter not yet compiled/run in ROS.
Task 3 portable policy: missing-header RED, then clang++ -std=c++17 -Wall -Wextra -Werror tests/test_policies.cpp GREEN. Acquisition and Detector integration authored, Linux compilation/hardware pending. FrameGate rejects old capture timestamps and prior control generations.
Task 4: managed tracker patch authored and reverse/check verified; standalone handoff policy tested. ROS integration test authored in ros_tests/test_handoff_ros.py but cannot run here.
Task 5: portable protocol, firmware watchdog simulator and deterministic end-to-end policy replay pass. Serial ROS node authored, no real port opened.
Task 6: opt-in launch/config, pinned-source Dockerfile, build/protocol docs and portable check script authored. ROS and hardware gates remain pending.
Regression pass: reproduced float32 pi boundary rejection, stability surviving image timeout, and conflicting-ID stability accumulation. Added three RED tests then fixed; 24 unittest cases GREEN.
Environment: macOS ARM64, no rclpy/colcon; Docker client exists but daemon is stopped. Python compileall initially attempted macOS cache outside sandbox; explicit /tmp cache fixes the verification command, without permissions changes.
Final review: independent read-only reviewer dispatched per requesting-code-review skill; awaiting report.
Final review: completed by independent read-only reviewer, 2 Important / 0 confirmed Critical. Accepted both findings; corrected serial/tracker time ordering on clock rollback and correlated feedback to recent sent ACKs. New tests observed RED then GREEN, including retransmission not refreshing old ACKs.
Final ruling: ROS/DDS/TF, V4L2 and SDK correctness cannot be certified on this host — provided an explicit synthetic ROS integration test and scripts/check_ros.sh for target validation — no claim of ROS build or hardware success.
Final ruling: no independent second review; one correction pass as execution skill specifies. All declined environmental judgments retained in verification.md as pending gates.

2026-10-21 USB migration: user requested copying CUADC multirotor usb_cam, explicitly excluding video resize publication. Copied source at CUADC 9ecf565, retained license/origin hashes; removed output-dimension APIs and 400x325-specific configuration. Four raw_mjpeg driver instances feed latest-frame rm_search subscriptions; driver preserves bytesused and capture timestamps. New Python launch-contract tests observed RED then GREEN; portable C++ RawFrame/LatestFrame tests likewise. Original CUADC checkout untouched. Target ROS/hardware verification remains pending.
USB migration independent review: one Important found (cached epoch shift becomes stale after wall-clock changes). Corrected per-frame capture-clock conversion; added C++ forward/backward clock-step regression assertions and required monotonic V4L2 flags for the raw mmap path. No confirmed Critical findings. Linux/ROS and hardware judgments remain pending.
