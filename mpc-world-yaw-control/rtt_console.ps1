# 连接 OpenOCD 的 RTT server，在控制台显示 SEGGER RTT 日志
# 用法（先让 openocd 跑起来并执行了 rtt server start 9090 0）：
#   powershell -ExecutionPolicy Bypass -File .\rtt_console.ps1
#   powershell -ExecutionPolicy Bypass -File .\rtt_console.ps1 -Port 9090
param(
    [int]$Port = 9090,
    [string]$Target = '127.0.0.1'
)

$ErrorActionPreference = 'Stop'

try {
    $client = New-Object System.Net.Sockets.TcpClient
    $client.Connect($Target, $Port)
} catch {
    Write-Host "连接 $Target`:$Port 失败：$($_.Exception.Message)" -ForegroundColor Red
    Write-Host "请确认 openocd 已经在跑，并且执行过：" -ForegroundColor Yellow
    Write-Host '  rtt start' -ForegroundColor Yellow
    Write-Host '  rtt server start 9090 0' -ForegroundColor Yellow
    exit 1
}

Write-Host "已连接 $Target`:$Port，Ctrl+C 退出" -ForegroundColor Green
$stream = $client.GetStream()
$buffer = New-Object byte[] 8192

while ($client.Connected) {
    $n = $stream.Read($buffer, 0, $buffer.Length)
    if ($n -le 0) { break }
    [Console]::Write([System.Text.Encoding]::ASCII.GetString($buffer, 0, $n))
}

Write-Host "`n连接已断开" -ForegroundColor Yellow
$client.Close()
