param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$env:PATH = (Split-Path $compilerPath) + ';' + $env:PATH
$outputDir = Join-Path $projectRoot 'build/host-control'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
$env:TMP = $outputDir
$env:TEMP = $outputDir
$folders = @('tests/control/stubs','application','application/chassis','application/typedef',
    'application/other','application/IMU','application/gimbal','application/robot_cmd',
    'application/shoot','application/app_test','application/communication',
    'bsp/boards','components/controller','components/support')
$includes = $folders | ForEach-Object { '-I' + (Join-Path $projectRoot $_) }
$exe = Join-Path $outputDir 'chassis-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_chassis_reconnect.c') -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw 'Chassis reconnect harness compile failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'Chassis reconnect tests failed' }
$yawExe = Join-Path $outputDir 'big-yaw-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_big_yaw_reconnect.c') -lm -o $yawExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw reconnect harness compile failed' }
& $yawExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw reconnect tests failed' }
$upperExe = Join-Path $outputDir 'upper-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=1 @includes `
    (Join-Path $PSScriptRoot 'test_upper_reconnect.c') -lm -o $upperExe
if ($LASTEXITCODE -ne 0) { throw 'Upper reconnect harness compile failed' }
& $upperExe
if ($LASTEXITCODE -ne 0) { throw 'Upper reconnect tests failed' }
$pitchExe = Join-Path $outputDir 'pitch-reconnect.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_pitch_reconnect.c') -lm -o $pitchExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch reconnect harness compile failed' }
& $pitchExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch reconnect tests failed' }
$shootExe = Join-Path $outputDir 'shoot-link.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_shoot_link.c') -lm -o $shootExe
if ($LASTEXITCODE -ne 0) { throw 'Shooter link harness compile failed' }
& $shootExe
if ($LASTEXITCODE -ne 0) { throw 'Shooter link tests failed' }

# Real world controller + real PID; only the hardware clock is replaced.
$worldExe = Join-Path $outputDir 'world-yaw.exe'
& $Compiler -std=c11 -O2 -Wall -Wextra -Werror @includes `
    (Join-Path $PSScriptRoot 'test_world_yaw.c') `
    (Join-Path $projectRoot 'application/gimbal/world_yaw.c') `
    (Join-Path $projectRoot 'components/controller/pid.c') -lm -o $worldExe
if ($LASTEXITCODE -ne 0) { throw 'World yaw compile failed' }
& $worldExe
if ($LASTEXITCODE -ne 0) { throw 'World yaw tests failed' }
$pitchWorldExe = Join-Path $outputDir 'world-pitch.exe'
& $Compiler -std=c11 -O2 -Wall -Wextra -Werror @includes `
    (Join-Path $PSScriptRoot 'test_world_pitch.c') `
    (Join-Path $projectRoot 'application/gimbal/world_pitch.c') -lm -o $pitchWorldExe
if ($LASTEXITCODE -ne 0) { throw 'World pitch compile failed' }
& $pitchWorldExe
if ($LASTEXITCODE -ne 0) { throw 'World pitch tests failed' }
$pitchLimitExe = Join-Path $outputDir 'world-pitch-limits.exe'
& $Compiler -std=c11 -O2 -Wall -Wextra -Werror @includes `
    (Join-Path $PSScriptRoot 'test_world_pitch_limits.c') `
    (Join-Path $projectRoot 'application/gimbal/world_pitch.c') -lm -o $pitchLimitExe
if ($LASTEXITCODE -ne 0) { throw 'World pitch limits compile failed' }
& $pitchLimitExe
if ($LASTEXITCODE -ne 0) { throw 'World pitch limits tests failed' }
$attitudeExe = Join-Path $outputDir 'imu-attitude.exe'
& $Compiler -std=c11 -O2 -Wall -Wextra -Werror @includes `
    (Join-Path $PSScriptRoot 'test_imu_attitude.c') `
    (Join-Path $projectRoot 'application/IMU/imu_heading.c') -lm -o $attitudeExe
if ($LASTEXITCODE -ne 0) { throw 'IMU attitude compile failed' }
& $attitudeExe
if ($LASTEXITCODE -ne 0) { throw 'IMU attitude tests failed' }
$visionExe = Join-Path $outputDir 'vision-world.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 @includes `
    ('-I' + (Join-Path $projectRoot 'application/communication')) `
    (Join-Path $PSScriptRoot 'test_vision_world_integration.c') -lm -o $visionExe
if ($LASTEXITCODE -ne 0) { throw 'Vision world integration compile failed' }
& $visionExe
if ($LASTEXITCODE -ne 0) { throw 'Vision world integration tests failed' }
$peerGateExe = Join-Path $outputDir 'peer-feedback-gate.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=1 @includes `
    (Join-Path $PSScriptRoot 'test_peer_feedback_gate.c') -lm -o $peerGateExe
if ($LASTEXITCODE -ne 0) { throw 'Peer feedback gate compile failed' }
& $peerGateExe
if ($LASTEXITCODE -ne 0) { throw 'Peer feedback gate tests failed' }
$pitchMitExe = Join-Path $outputDir 'pitch-mit-lead.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_pitch_mit_lead.c') -lm -o $pitchMitExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch MIT lead harness compile failed' }
& $pitchMitExe
if ($LASTEXITCODE -ne 0) { throw 'Pitch MIT lead tests failed' }
$couplingExe = Join-Path $outputDir 'big-yaw-coupling.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_big_yaw_coupling.c') -lm -o $couplingExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw coupling harness compile failed' }
& $couplingExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw coupling tests failed' }
$decelExe = Join-Path $outputDir 'big-yaw-decel-fault.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_big_yaw_decel_and_fault.c') -lm -o $decelExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw decel/fault harness compile failed' }
& $decelExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw decel/fault tests failed' }
$zeroDriftExe = Join-Path $outputDir 'big-yaw-zero-drift.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_big_yaw_zero_drift.c') -lm -o $zeroDriftExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw zero drift harness compile failed' }
& $zeroDriftExe
if ($LASTEXITCODE -ne 0) { throw 'Big yaw zero drift tests failed' }
$stictionExe = Join-Path $outputDir 'small-yaw-home-stiction.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_small_yaw_home_stiction.c') -lm -o $stictionExe
if ($LASTEXITCODE -ne 0) { throw 'Small yaw home stiction harness compile failed' }
& $stictionExe
if ($LASTEXITCODE -ne 0) { throw 'Small yaw home stiction tests failed' }
$jamExe = Join-Path $outputDir 'shoot-jam-threshold.exe'
& $Compiler -std=c11 -O2 -fwhole-program -ffunction-sections -fdata-sections '-Wl,--gc-sections' `
    -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 -DPC_LINK_ENABLE=0 @includes `
    (Join-Path $PSScriptRoot 'test_shoot_jam_threshold.c') -lm -o $jamExe
if ($LASTEXITCODE -ne 0) { throw 'Shoot jam threshold harness compile failed' }
& $jamExe
if ($LASTEXITCODE -ne 0) { throw 'Shoot jam threshold tests failed' }