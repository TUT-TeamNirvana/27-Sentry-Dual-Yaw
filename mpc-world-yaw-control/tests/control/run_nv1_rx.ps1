# 在仓库根目录运行。仅替代硬件依赖，使用实际 USB 队列、解析器及 CRC。
$ErrorActionPreference = 'Stop'
$dir = 'build/nv1_rx_test'
New-Item -ItemType Directory -Force -Path $dir | Out-Null
foreach ($header in 'robot_param.h','bsp_log.h','usbd_cdc_if.h','usb_device.h','IMU.h','bsp_dwt.h') {
    Set-Content -Path "$dir/$header" -Value '/* 测试硬件接口见 test_nv1_rx.c */' -Encoding utf8
}
gcc -std=c11 -Wall -Wextra "-I$dir" -Itests/vision_protocol/stubs -Iapplication/communication -Icomponents/support tests/control/test_nv1_rx.c application/communication/nv1_protocol.c application/communication/sp_vision_protocol.c components/support/CRC8_CRC16.c -o "$dir/test.exe"
if ($LASTEXITCODE) { throw '测试编译失败' }
& "$dir/test.exe"
if ($LASTEXITCODE) { throw '测试失败' }
