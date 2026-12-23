param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$outputDir = Join-Path $root 'build/host-vision-protocol'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
$exe = Join-Path $outputDir 'sp-vision-protocol.exe'
& $compilerPath -std=c11 -O2 -Wall -Wextra -Werror `
    ('-I' + (Join-Path $PSScriptRoot 'stubs')) `
    ('-I' + (Join-Path $root 'application/communication')) `
    ('-I' + (Join-Path $root 'components/support')) `
    (Join-Path $root 'application/communication/sp_vision_protocol.c') `
    (Join-Path $root 'components/support/CRC8_CRC16.c') `
    (Join-Path $PSScriptRoot 'test_sp_vision_protocol.c') -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw 'SP vision protocol compile failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'SP vision protocol tests failed' }
