param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$env:PATH = (Split-Path $compilerPath) + ';' + $env:PATH
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$outputDir = Join-Path $projectRoot 'build/host-board-link'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
foreach ($role in @(0, 1)) {
    $exe = Join-Path $outputDir "board-link-$role.exe"
    & $Compiler -std=c11 -Wall -Wextra -Werror "-DROBOT_BOARD_ROLE=$role" `
        "-I$PSScriptRoot/stubs" "-I$projectRoot/application" `
        (Join-Path $PSScriptRoot 'test_board_link.c') -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "Compile failed for role $role" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Tests failed for role $role" }
}
$txExe = Join-Path $outputDir 'can-tx.exe'
& $Compiler -std=c11 -Wall -Wextra -Werror "-I$PSScriptRoot/stubs" `
    (Join-Path $PSScriptRoot 'test_can_tx.c') -o $txExe
if ($LASTEXITCODE -ne 0) { throw 'CAN TX harness compile failed' }
& $txExe
if ($LASTEXITCODE -ne 0) { throw 'CAN TX tests failed' }
