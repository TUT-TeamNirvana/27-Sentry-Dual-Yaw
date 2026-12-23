# Execution ledger

Plan: docs/2026-12-08-tdt-navigation-plan.md

Ruling: user request authorizes the proposed new integration package and its internal interfaces. Existing upstream interfaces, vision and firmware remain subject to the plan's explicit approval gate.
Ruling: new files are isolated in src/tdt_navigation on feat/tdt-navigation. Existing dirty launch/config/evidence files are preserved. No commits or pushes are authorized in this task.
Ruling: retain the existing tdt-nav-kit checkout at 814d5ce; compile an isolated, unmodified worktree at the design's b85e90d.
Ruling: all unknown deployment measurements remain null; synthetic tests are never production calibration.

Preflight: Task 0 -> 2/3/6/7 requires measured SiteCalibration: absent, so software-only tests can proceed, hardware motion is blocked.
Preflight: 2 -> 4/5/7 must share epoch/frame revision; frontend instance ID is also mandatory because epoch can repeat across processes.
Preflight: 3/4 -> 5 use one row-major 0/255 immutable hard-grid snapshot. Observation stamp and content revision are separate.
Preflight: 5 -> 6 output is geometric path, with no invented per-point timing.
Preflight: 6/7 -> serial bridge requires an approved atomic velocity/orientation/epoch/expiry contract; neither inspected vision protocol supplies it.

Task 0: in progress. Ubuntu 22.04.5, aarch64, ROS Humble, Python 3.10.12, CMake 3.22.1; no Conda active. 8 CPUs (4 A55 + 4 A76), 7.7 GiB RAM, ~1.6 GiB free disk. No motion tests authorized.
Task 1: started. Eigen 3.4, OpenCV 4.5.4, yaml-cpp 0.7, gtest 1.11 installed. OSQP/OsqpEigen absent; building fixed versions locally.
Task 1 ruling: observed YAstar returns the start point alone on no-path (yastar.cpp failure branch). The raw-library test's empty-vector assumption was incorrect. Assert the actual sentinel here; the integration planner must reject it as no-path and has a separate sealed-wall test. This changes no navigation acceptance criterion.
Task 2: synthetic full-turn and independent chassis/gimbal tests passed (2 tests); hardware extrinsics unavailable.
Task 3: coordinate conversion, unknown semantics, conservative inflation and supercover corner tests passed (3 tests); actual site map/three anchors unavailable.

## Resumed navigation integration (2026-12-08)
User explicitly resumed software integration/build/offline verification; mechanical calibration and SP25 navigation protocol are still unavailable (confirmed by user). No motion, firmware, vision interfaces, upstream business logic, commit or push is authorized.
Input → atomic ZLIO frame + matched backend state/map→odom → IMU-to-axis compensation → static/dynamic hard map → pinned YAstar/OSQPCorridor → map-aware tracker → atomic expiring preview. Startup: validated map/config → preview node → upstream localization/replay (separate isolated domain); goals only after inputs are trusted.
Ruling: finish new package internal interfaces and preview-only runtime under the user's resumed authorization; do not change existing upstream interfaces or invent an SP25 wire protocol. Cost if wrong: hardware control still requires explicit protocol integration.
Ruling: uploaded RMUL2027 map is a planning projection, not a 3D localization map. Preserve original; export a separate binary map with hashes and conservative unknown handling. Identity alignment belongs only to the synthetic fixture. Cost if wrong: no real field alignment is certified.
Observed: loading old installed shared libraries ahead of newly built libraries caused ABI mismatch/segfaults on the first test attempt. Corrected test environment, not algorithms, to use this build's libraries. Real baseline: 3 failing groups.
Verified intermediate: obstacle evidence bounds, transform/range validation, tracker fault recovery/map chord checks, old completion request identity, current branch recertification and segment endpoint regression passed 11/11 groups.
Measured: original 512x352 map inflation 796.52–798.09 ms (5 samples). OpenCV erosion with the identical cell-square kernel: steady samples 7.13–7.15 ms, first 10.88 ms. Exhaustive small-grid/reference comparisons cover several radii; no input rate was reduced.
Observed ROS closed-loop first run: starts and moves using actual T-DT, but fails near goal; YAstar uses the same single-node result for no-path and same-cell zero-edge routes. Added failing same-cell endpoint test; retaining continuous endpoints for OSQPCorridor, not substituting a different planner.
Final review: independent read-only reviewer identified three Important issues. Added regressions and observed obstacles_test/runtime_inputs_test fail before changes (review-red log). Fix pass retains evidence across frame_revision-only map corrections (clear only on instance/epoch reset); rejects projections while newer state/TF remains uncommitted; accepts obstacle-clearing rays only when caller supplies measured per-point origins in the same deskewed reference frame.
Ruling: FrontendFrame has deskewed endpoints but no per-point ray origins. Runtime therefore retains obstacles conservatively and does NOT clear them by an invented reference-IMU ray. Pure tests can supply exact synthetic origins. Production dynamic clearing requires a separate approved upstream data-contract change or a measured bounded-uncertainty method. Cost: moving objects can leave conservative occupied regions, potentially blocking future routes; evidence-capacity exhaustion explicitly makes the layer unhealthy.
Ruling: worker is bounded to one job/completion and discards late results, but OSQP has no hard interruption guarantee (existing local build reports PROFILING disabled). Keep this limit explicit rather than adding an unrequested watchdog/process architecture. Cost: worst-case solver shutdown/vision co-load is not certified; preview-only operation does not control hardware.
Observed build-environment constraint: colcon waited before executing a compiler in the restricted tool environment; minimal asyncio.create_subprocess_exec('/bin/true') also stalled there, while the identical probe returned exit 0 in the authorized environment. Stopped only our stalled colcon and reran build there. No source change used to hide this tool-environment behavior.

Final: all three independent Important review findings fixed with failing-then-passing regressions; added same-stamp changed-transform revocation. Final navigation suite 15/15 groups green, workspace colcon summary 324 tests / 0 errors / 0 failures / 0 skipped. Standalone installed consumer compiled and ran. Original uploaded map 69-file SHA256 audit passed.
Observed unrelated test defect: upstream warm-reset no-mutation test computed a group difference and demanded exact zero. Instrumented proof showed every state field exactly unchanged and difference(previous,previous)=1.38882e-41. Changed only that assertion into strict field equality; no tolerance relaxation or runtime source change. Full frontend and backend suites then passed.
Final: reproducible full build script pins local GTSAM 4.2.2 in addition to navigation dependencies; six packages built successfully. Final inflation uses square erosion + exact distance transform, with exhaustive reference equality including sqrt-boundary radii. Final offline control intervals: median 19.99 ms, p95 22.89 ms, p99 30.12 ms, max 31.83 ms; not a hard real-time claim.
Final: real-bag mapping replay passed (80 trusted exact frame/TF/state associations, 1528 map odometry); historical prior-map replay passed (659 trusted associations, 12540 map odometry). Neither proves alignment to the uploaded competition map.
Final: implementation/verification artifact and remaining physical/data-contract gates are in evidence/validation.md. No commits, pushes, serial output or vehicle motion. No Minor polishing work added; solver hard-interruption/vision co-load/hardware precision remain explicitly not verified.
