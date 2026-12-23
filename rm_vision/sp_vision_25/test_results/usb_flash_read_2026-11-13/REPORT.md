# USB flash read-only check — 2026-11-13

Lexar USB Flash Drive, serial 0498763175851895, /dev/sda, capacity 61865984000 bytes (~57.6 GiB), exFAT partition /dev/sda1. Physical USB path 6-1 on the RK3588 xHCI host, negotiated 5000 Mbit/s. No filesystem was initially mounted. User data was not written, reformatted or repaired.

Read-only dd with iflag=direct, 4 MiB blocks, 128 blocks (512 MiB) per region; destination /dev/null. Direct I/O avoids Linux page-cache throughput but does not disable the drive internal cache. Timing is host wall time around the subprocess, including launch/wait overhead. This is 1.5 GiB sampling, not a complete 57.6 GiB media scan.

| Region | Offset bytes | MB/s (decimal) | MiB/s | Exit |
|---|---:|---:|---:|---:|
| start | 0 | 31.93 | 30.45 | 0 |
| middle | 30664556544 | 105.33 | 100.45 | 0 |
| end | 61329113088 | 109.58 | 104.51 | 0 |

All three sampled ranges read successfully. Different regions had different measured rates; do not report 109.6 MB/s as a whole-drive guaranteed rate or treat 5 Gbit/s signaling as usable payload throughput.

The partition was temporarily mounted with ro,nosuid,nodev,noexec. Effective mount options were verified read-only. A bounded directory scan found a regular file; the first 8 MiB was read and hashed. No reference checksum exists, so this proves sample readability, not file integrity or absence of all corruption. Temporary mount was successfully removed.

## Observed filesystem warning

The kernel warned: exFAT volume was not properly unmounted, and data may be corrupt. No fsck or repair was performed. This is a filesystem-state warning, not a detected USB read I/O failure. Before/after raw kernel logs are retained.

This USB3 port can complete the sampled USB mass-storage reads, including measured rates above USB2 signaling capacity. It is not evidence that MindVision USB3Vision control, its cable/power requirements, SDK or firmware are correct; it does not alone diagnose the earlier -52 camera errors.

Raw commands, times, exit codes, drive identity, USB tree, file sample hash and mount/unmount records: summary.json and per-region logs. No full-media scan, write endurance, repair or absolute electrical validation was done.
