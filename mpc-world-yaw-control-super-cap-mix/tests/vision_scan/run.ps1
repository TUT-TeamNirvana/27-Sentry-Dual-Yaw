param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$compilerPath = if (Test-Path -LiteralPath $Compiler) { (Resolve-Path -LiteralPath $Compiler).Path } else { (Get-Command $Compiler -ErrorAction Stop).Source }
$env:PATH = (Split-Path $compilerPath) + ';' + $env:PATH
$exe = Join-Path $root 'build/host-control/vision_scan.exe'
$include = '-I' + $PSScriptRoot
& $compilerPath -std=c11 -O2 -Wall -Wextra -Werror `
    (Join-Path $PSScriptRoot 'vision_scan_state.c') `
    (Join-Path $PSScriptRoot 'test_vision_scan.c') `
    $include -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw 'Vision scan harness compile failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'Vision scan tests failed' }
