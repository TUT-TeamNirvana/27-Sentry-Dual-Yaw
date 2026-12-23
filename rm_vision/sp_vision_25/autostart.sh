#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="build/rk3588-unified"
CONFIG_PATH="configs/rk3588_sentry.yaml"
CHECK_CONFIG=0
DAEMON_MODE=0

usage() {
  cat <<'EOF'
Usage: ./autostart.sh [options]
  --config <path>     YAML config path (default: configs/rk3588_sentry.yaml)
  --build-dir <dir>   CMake build directory (default: build/rk3588-unified)
  --check-config      Validate config and algorithm modules without opening hardware
  --daemon            Launch in detached screen session (requires screen)
  -h, --help          Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --config)
      [[ $# -ge 2 ]] || { echo "Missing value for --config" >&2; exit 2; }
      CONFIG_PATH="$2"
      shift 2
      ;;
    --build-dir)
      [[ $# -ge 2 ]] || { echo "Missing value for --build-dir" >&2; exit 2; }
      BUILD_DIR="$2"
      shift 2
      ;;
    --check-config)
      CHECK_CONFIG=1
      shift
      ;;
    --daemon)
      DAEMON_MODE=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

cd "$SCRIPT_DIR"

if [[ "$BUILD_DIR" != /* ]]; then
  BUILD_DIR="$SCRIPT_DIR/$BUILD_DIR"
fi
if [[ "$CONFIG_PATH" != /* ]]; then
  CONFIG_PATH="$SCRIPT_DIR/$CONFIG_PATH"
fi

BIN_PATH="$BUILD_DIR/sp_vision_rk3588"
if [[ ! -x "$BIN_PATH" ]]; then
  echo "[autostart] Missing executable: $BIN_PATH" >&2
  echo "[autostart] Build first: cmake -S . -B build/rk3588-unified -DSP_CAMERA_ENABLE_MPP=ON -DSP_CAMERA_ENABLE_LIBUVC=ON -DCMAKE_CXX_FLAGS='-I/usr/include/rockchip' -DCMAKE_BUILD_TYPE=Release && cmake --build build/rk3588-unified -j\$(nproc)" >&2
  exit 1
fi

if [[ ! -f "$CONFIG_PATH" ]]; then
  echo "[autostart] Missing config file: $CONFIG_PATH" >&2
  exit 1
fi

mkdir -p "$SCRIPT_DIR/logs"

CMD=("$BIN_PATH" "$CONFIG_PATH")
if [[ "$CHECK_CONFIG" -eq 1 ]]; then
  CMD+=(--check-config)
fi

if [[ "$DAEMON_MODE" -eq 1 ]]; then
  if [[ "$CHECK_CONFIG" -eq 1 ]]; then
    echo "[autostart] --daemon cannot be combined with --check-config" >&2
    exit 2
  fi
  command -v screen >/dev/null 2>&1 || { echo "[autostart] screen is not installed" >&2; exit 1; }
  LOG_FILE="$SCRIPT_DIR/logs/$(date "+%Y-%m-%d_%H-%M-%S").screenlog"
  exec screen -L -Logfile "$LOG_FILE" -d -m "${CMD[@]}"
else
  exec "${CMD[@]}"
fi
