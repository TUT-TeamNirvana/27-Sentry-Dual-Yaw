#!/usr/bin/env bash
# RK3588 USB 3.0 stability & performance lock script.
# Prevents DMC (DDR) dynamic frequency switching stalls and keeps xHCI IRQs on an A76 big core.
set -euo pipefail

XHCI_IRQ_CPU="${XHCI_IRQ_CPU:-6}"
USBFS_MEMORY_MB="${USBFS_MEMORY_MB:-1000}"

for gov in /sys/class/devfreq/*dmc*/governor; do
  [ -w "$gov" ] && echo performance > "$gov"
done

for gov in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
  [ -w "$gov" ] && echo performance > "$gov"
done

if [ -w /sys/module/usbcore/parameters/usbfs_memory_mb ]; then
  echo "$USBFS_MEMORY_MB" > /sys/module/usbcore/parameters/usbfs_memory_mb
fi

if [ -w /sys/module/usbcore/parameters/autosuspend ]; then
  echo -1 > /sys/module/usbcore/parameters/autosuspend
fi

for ctrl in /sys/bus/usb/devices/usb6/power/control /sys/bus/usb/devices/6-*/power/control; do
  [ -w "$ctrl" ] && echo on > "$ctrl"
done

for dev in /sys/bus/usb/devices/*; do
  [ -f "$dev/idVendor" ] || continue
  vid=$(cat "$dev/idVendor" 2>/dev/null || true)
  pid=$(cat "$dev/idProduct" 2>/dev/null || true)
  serial=$(cat "$dev/serial" 2>/dev/null || true)
  case "${vid}:${pid}:${serial}" in
    2ba2:*:*|f622:*:*|0bda:5856:*|0001:0001:JR01|0002:0002:JR02|0003:0003:JR03|0004:0004:JR04|35d6:2510:*|1a86:8091:*)
      [ -w "$dev/power/autosuspend" ] && echo -1 > "$dev/power/autosuspend"
      [ -w "$dev/power/control" ] && echo on > "$dev/power/control"
      ;;
  esac
done

for irq in $(awk '/xhci/ {gsub(":","",$1); print $1}' /proc/interrupts); do
  if [ -w "/proc/irq/$irq/smp_affinity_list" ]; then
    echo "$XHCI_IRQ_CPU" > "/proc/irq/$irq/smp_affinity_list"
  fi
done

echo "[rk3588-usb3-perf] dmc=$(cat /sys/class/devfreq/dmc/governor 2>/dev/null || echo n/a)@$(cat /sys/class/devfreq/dmc/cur_freq 2>/dev/null || echo n/a)"
echo "[rk3588-usb3-perf] usbfs_memory_mb=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb 2>/dev/null || echo n/a) autosuspend=$(cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null || echo n/a)"
for irq in $(awk '/xhci/ {gsub(":","",$1); print $1}' /proc/interrupts); do
  echo "[rk3588-usb3-perf] xhci_irq_${irq}_affinity=$(cat /proc/irq/$irq/smp_affinity_list 2>/dev/null || echo n/a)"
done
echo "[rk3588-usb3-perf] cpu_gov=$(sort -u /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor 2>/dev/null | tr '\n' ' ')"
