param([ValidateRange(1,300)][int]$Duration=60)
$ErrorActionPreference='Stop'
$python='D:/Codex/tools/windows-mcp-0.8.9/Scripts/python.exe'
if (!(Test-Path $python)) { throw "Python missing: $python" }
# Existing repository Tk viewer reads OpenOCD TCP; it never opens or halts the probe.
$output=Join-Path $PSScriptRoot ('build/rtt-viewer-'+(Get-Date -Format 'yyyyMMdd-HHmmss')+'.csv')
& $python (Join-Path $PSScriptRoot 'tools/pid_rtt.py') --host 127.0.0.1 --port 9091 --plot --duration $Duration --output $output
if ($LASTEXITCODE -ne 0) { throw 'RTT TCP viewer failed. Start the RTT server first.' }
