# MPP YUV + RGA versus MPP RGB + CPU channel swap

## Scope and controls

RK3588, installed MPP 1.3.9, OpenCV 4.5.4. Four preloaded 1600x1300 JPEGs
from the earlier four-camera run, replayed at 10 FPS per camera, same process,
four decoder threads and four contexts. CPU affinity 4-7 is checked for every
observed thread; cv::setNumThreads(4) is logged. No live USB acquisition, control,
navigation, serial communication, JPEG file I/O or PNG writing in formal timing.
No kernel or governor configuration was changed. This is not maximum-throughput
measurement, long-run stability, or end-to-end sensor latency.

A1 (RGA) -> B (RGB) -> A2 (RGA), each 10 s warmup + 120 s formal.
Every formal run produced 1200 BGR frames per camera (4800 total), exit 0.
Both paths use three reusable DMA output slots, the same capacity, MPP task flow,
deadlines, JPEG validation and consumer lease contract. Test-only source copies
preserve production code. RGB output is read by CPU and cv::cvtColor RGB2BGR
writes into the same type of DMA-backed BGR destination; requisite CPU/DMA cache
synchronization is included in the conversion stage. Initialization and lease
release are outside per-frame decode wall time; formal process CPU includes
all process threads. CSV logs are written after the run, to bounded fixed-count
per-camera collections. The output pool is not bypassed or replaced by fake data.

## Measured comparison

RGA columns pool A1 and A2 frame timings; process CPU is the mean of their
formal getrusage process CPU measurements. 100% CPU means one core, not all cores.
Wall time uses steady_clock. MPP stage includes JPEG input copy/sync, submission,
completion and output validation. Color stage includes conversion and DMA sync.
The overall interval ends when the BGR owner returns to the test consumer.

| Metric | MPP YUV + RGA BGR | MPP RGB + CPU RGB2BGR |
|---|---:|---:|
| Output FPS, each / total | 10 / 40 | 10 / 40 |
| Process CPU (one-core scale) | 3.36% | 100.50% |
| Mean total (ms) | 8.892 | 27.435 |
| p95 total (ms) | 12.091 | 36.422 |
| Mean MPP stage (ms) | 6.389 | 7.786 |
| Mean conversion/sync stage (ms) | 2.494 | 19.644 |

## Resources and repeatability

- rga_A1: CPU 3.377%; RSS 74.84-74.84 MiB; total mean 8.882 ms, p95 12.100 ms.
  Sensor/frequency ranges: `{"frequency_khz": {"policy0": {"max": 1800000, "min": 1008000}, "policy4": {"max": 2256000, "min": 408000}, "policy6": {"max": 2352000, "min": 408000}}, "temperature_millic": {"bigcore0-thermal": {"max": 34230, "min": 30538}, "bigcore1-thermal": {"max": 34230, "min": 30538}, "center-thermal": {"max": 31461, "min": 29615}, "gpu-thermal": {"max": 31461, "min": 29615}, "littlecore-thermal": {"max": 33307, "min": 30538}, "npu-thermal": {"max": 31461, "min": 29615}, "soc-thermal": {"max": 33307, "min": 30538}}}`
- rgb_B: CPU 100.502%; RSS 75.03-75.03 MiB; total mean 27.435 ms, p95 36.422 ms.
  Sensor/frequency ranges: `{"frequency_khz": {"policy0": {"max": 1800000, "min": 408000}, "policy4": {"max": 2256000, "min": 408000}, "policy6": {"max": 2352000, "min": 408000}}, "temperature_millic": {"bigcore0-thermal": {"max": 32384, "min": 30538}, "bigcore1-thermal": {"max": 32384, "min": 30538}, "center-thermal": {"max": 31461, "min": 30538}, "gpu-thermal": {"max": 31461, "min": 30538}, "littlecore-thermal": {"max": 32384, "min": 30538}, "npu-thermal": {"max": 31461, "min": 30538}, "soc-thermal": {"max": 32384, "min": 30538}}}`
- rga_A2: CPU 3.338%; RSS 74.82-74.82 MiB; total mean 8.902 ms, p95 12.087 ms.
  Sensor/frequency ranges: `{"frequency_khz": {"policy0": {"max": 1800000, "min": 1008000}, "policy4": {"max": 2256000, "min": 408000}, "policy6": {"max": 2352000, "min": 408000}}, "temperature_millic": {"bigcore0-thermal": {"max": 32384, "min": 30538}, "bigcore1-thermal": {"max": 32384, "min": 30538}, "center-thermal": {"max": 31461, "min": 29615}, "gpu-thermal": {"max": 31461, "min": 29615}, "littlecore-thermal": {"max": 32384, "min": 30538}, "npu-thermal": {"max": 31461, "min": 30538}, "soc-thermal": {"max": 32384, "min": 30538}}}`

Temperatures/frequencies are observational, not proof of all throttling states.
Main shared CPU policies and actual loaded library paths are in monitor.jsonl
and process_maps.txt. Actual frequency is especially relevant to CPU conversion.

## Interpretation

Under this measured deployment and output contract, keep MPP YUV + RGA:
its total mean is about 3.09 times shorter, and p95 about 3.01 times shorter.
Both meet the fixed 40 FPS input, so do not claim higher measured output FPS.
The observed dominant cost of RGB is the combined CPU channel-swap and cache
synchronization stage. This does not isolate cache synchronization from pixel
processing or prove that all RGB implementations are slower. DMA cacheability,
normal-RAM output pooling, other CPU clocks/thread counts, and direct RGB model
inputs could change results and were not varied here. These are hypotheses for
future work, not demonstrated optimizations.

Image checks for all four outputs are saved in image_check.json; stage performance
is not an accuracy metric. Trace tests are separate from formal runs, to avoid
strace overhead contaminating timing. hardware_proof.json verifies both MPP paths
and RGA ioctls only in the RGA path. Failed validation is fatal; no silent fallback.

## Reproduction and evidence

Run from repository root:

```sh
python3 test_results/mpp_rgb_vs_rga/prepare_sources.py
bash test_results/mpp_rgb_vs_rga/build.sh
# Exact formal commands, working directory and monitor scope:
# rga_A1/command.json, rgb_B/command.json, rga_A2/command.json
python3 test_results/mpp_rgb_vs_rga/summarize.py
```

Original JPEG hashes: config.json. Source baseline hash: source_hashes.json.
Raw per-frame CSV, process CPU, per-core loads, RSS, temperatures, frequencies,
thread affinity and logs are preserved under each run directory. Replaying saved
JPEGs excludes USB callback overhead, explaining why CPU values must not be
compared directly to earlier live-camera benchmark percentages.
