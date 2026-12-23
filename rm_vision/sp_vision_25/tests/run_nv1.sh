#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
b=${BUILD_DIR:-build/rk3588-unified}
nav=${NAV_ROOT:-../../rm_nav/workspaces/z-localization/src/tdt_navigation}
mcu=$(realpath "${MCU_ROOT:-../../mpc-world-yaw-control}")
tmp=$(mktemp -d)
comm="$mcu/application/communication"
support="$mcu/components/support"
# 只替代板级资源和时钟，USB 分流、SP、NV1、CRC 和超时均用原固件源码。
ln -s "$support/CRC8_CRC16.h" "$tmp/crc8_crc16.h"
for h in robot_param main bsp_log usbd_cdc_if usb_device IMU bsp_dwt; do
  touch "$tmp/$h.h"
done
cat > "$tmp/board.h" <<'C'
#include <stdint.h>
#include <stddef.h>
#define PC_LINK_ENABLE 1
#define __get_PRIMASK() 0
#define __disable_irq() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#define __DMB() ((void)0)
#define LOGINFO(...) ((void)0)
typedef struct { void *pClassData; unsigned dev_state; } USBD_HandleTypeDef;
typedef struct { unsigned TxState; } USBD_CDC_HandleTypeDef;
typedef struct { float q[4]; } IMUAttitude_t;
#define IMU_ReadAttitude(x) ((void)(x),0)
enum { USBD_OK=0, USBD_BUSY=1, USBD_STATE_CONFIGURED=2 };
#define CDC_Transmit_FS(b,n) USBD_BUSY
extern uint32_t test_tick;
#define HAL_GetTick() test_tick
#define DWT_Init() ((void)0)
#define DWT_GetTimeline_us() ((uint64_t)test_tick*1000ULL)
C
cat > "$tmp/board.c" <<'C'
USBD_HandleTypeDef hUsbDeviceFS;
uint32_t test_tick;
C
for src in "$tmp/board.c" "$comm"/{pc_usb_link,nv1_protocol,sp_vision_protocol}.c "$support/CRC8_CRC16.c"; do
  cc -std=c11 -O2 -Wall -Wextra -Werror -include "$tmp/board.h" -I"$tmp" -I"$comm" -I"$support" \
    -c "$src" -o "$tmp/$(basename "$src").o"
done
g++ -std=c++17 -Wall -Wextra -I. -Iio/serial/include -isystem /usr/include/eigen3 \
  -I"$tmp" -I"$comm" -I"$nav/include" -I"$nav/src/app" tests/nv1_pty.cpp "$tmp"/*.o \
  "$b/io/libio.a" "$b/io/serial/libserial.a" "$b"/tools/CMakeFiles/tools.dir/{logger,crc,math_tools}.cpp.o \
  -lyaml-cpp -lspdlog -lfmt -pthread -lutil -o "$tmp/nv1_pty"
cd "$tmp"
timeout 8 ./nv1_pty
