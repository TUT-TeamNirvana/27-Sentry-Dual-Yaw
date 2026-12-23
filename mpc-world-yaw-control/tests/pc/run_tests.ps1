param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$outputDir = Join-Path $root 'build/host-pc'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
$env:TMP = $outputDir
$env:TEMP = $outputDir
$folders = @('tests/control/stubs','tests/vision_protocol/stubs','application','application/chassis',
    'application/typedef','application/other','application/IMU','application/gimbal',
    'application/robot_cmd','application/shoot','application/app_test','application/communication',
    'bsp/boards','components/controller','components/support')
$includes = $folders | ForEach-Object { '-I' + (Join-Path $root $_) }
function Build-Run([string]$name, [string[]]$sources) {
    $exe = Join-Path $outputDir ($name + '.exe')
    & $compilerPath -std=c11 -O2 -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 @includes `
        @sources -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "$name compile failed" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "$name tests failed" }
}
$pcVision = @(
    (Join-Path $root 'application/communication/pc_vision.c'),
    (Join-Path $root 'components/support/CRC8_CRC16.c'),
    (Join-Path $PSScriptRoot 'test_pc_nav_parser.c')
)
Build-Run 'pc-nav-parser' $pcVision
$demuxSources = @(
    (Join-Path $root 'application/communication/pc_vision.c'),
    (Join-Path $root 'application/communication/sp_vision_protocol.c'),
    (Join-Path $root 'components/support/CRC8_CRC16.c'),
    (Join-Path $PSScriptRoot 'test_pc_demux_g2b.c')
)
Build-Run 'pc-demux-g2b' $demuxSources