#!/usr/bin/env python3
"""Run an independent camera command and record one-second process/system samples."""
import argparse
import datetime
import json
import os
from pathlib import Path
import subprocess
import time


def cpus():
    values = {}
    for line in Path('/proc/stat').read_text().splitlines():
        fields = line.split()
        if fields and fields[0].startswith('cpu'):
            v = list(map(int, fields[1:9]))
            values[fields[0]] = (sum(v), v[3] + v[4])
    return values


def sensors():
    temperatures = {}
    frequencies = {}
    for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
        try:
            temperatures[zone.joinpath('type').read_text().strip()] = int(zone.joinpath('temp').read_text())
        except OSError:
            continue
    for policy in Path('/sys/devices/system/cpu/cpufreq').glob('policy*'):
        try:
            frequencies[policy.name] = int(policy.joinpath('scaling_cur_freq').read_text())
        except OSError:
            continue
    return temperatures, frequencies


def camera_pid(pid):
    """Follow sudo/timeout wrappers; their CPU/RSS is not the camera process."""
    names = {'camera_bench', 'pipeline_bench', 'uvc_bandwidth', 'uvc_decode', 'usb_capture_cli', 'replay_jpeg', 'rgb_vs_rga_benc'}
    processes = {}
    # This vendor kernel omits /proc/PID/task/PID/children. Use PPid from stat.
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            value = path.read_text()
            fields = value.rsplit(')', 1)[1].split()
            processes[int(path.parent.name)] = (int(fields[1]), value.split('(', 1)[1].rsplit(')', 1)[0])
        except (FileNotFoundError, ProcessLookupError):
            continue
    for target, (_, name) in processes.items():
        if name not in names:
            continue
        ancestor = target
        while ancestor in processes:
            if ancestor == pid:
                return target
            parent = processes[ancestor][0]
            if parent == ancestor:
                break
            ancestor = parent
    return None


parser = argparse.ArgumentParser()
parser.add_argument('outdir', type=Path)
parser.add_argument('command', nargs=argparse.REMAINDER)
args = parser.parse_args()
args.outdir.mkdir(parents=True, exist_ok=True)
command = args.command[1:] if args.command[:1] == ['--'] else args.command
meta = {'command': command, 'cwd': os.getcwd(), 'start_wall': datetime.datetime.now().astimezone().isoformat(),
        'cpu_percent_definition': '100 percent equals one CPU core; total capacity is 800 percent',
        'sample_period_seconds': 1, 'clock_ticks_per_second': os.sysconf('SC_CLK_TCK')}
(args.outdir / 'command.json').write_text(json.dumps(meta, indent=2))
with (args.outdir / 'kernel_before.log').open('w') as f:
    subprocess.run(['dmesg'], stdout=f, stderr=subprocess.STDOUT)
begin = time.monotonic()
with (args.outdir / 'run.log').open('w') as log, (args.outdir / 'monitor.jsonl').open('w') as monitor:
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    previous = cpus()
    previous_ticks = 0
    previous_time = begin
    mapped = False
    tracked_pid = None
    while proc.poll() is None:
        now = time.monotonic()
        try:
            target = camera_pid(proc.pid)
            if target is None:
                time.sleep(1)
                continue
            stat = Path(f'/proc/{target}/stat').read_text().rsplit(')', 1)[1].split()
            ticks = int(stat[11]) + int(stat[12])
            if tracked_pid != target:
                previous_ticks = ticks
                tracked_pid = target
            status = Path(f'/proc/{target}/status').read_text().splitlines()
            rss = next(int(x.split()[1]) for x in status if x.startswith('VmRSS:'))
            current = cpus()
            loads = {}
            for cpu, (total, idle) in current.items():
                delta = total - previous[cpu][0]
                loads[cpu] = 100 * (1 - (idle - previous[cpu][1]) / delta) if delta else 0
            temps, freqs = sensors()
            sample = {'elapsed_s': now - begin, 'monotonic_s': now, 'rss_kib': rss,
                      'tracked_pid': target, 'tracked_comm': Path(f'/proc/{target}/comm').read_text().strip(),
                      'process_cpu_percent': 100 * (ticks - previous_ticks) / meta['clock_ticks_per_second'] / (now - previous_time),
                      'cpu_load_percent': loads, 'temperature_millic': temps, 'frequency_khz': freqs}
            sample['usb_alternate_settings'] = {
                f'1-1.2.{i}': Path(f'/sys/bus/usb/devices/1-1.2.{i}:1.1/bAlternateSetting').read_text().strip()
                for i in range(1, 5)
                if Path(f'/sys/bus/usb/devices/1-1.2.{i}:1.1/bAlternateSetting').exists()
            }
            monitor.write(json.dumps(sample) + '\n')
            monitor.flush()
            if not mapped and now - begin >= 2:
                try:
                    (args.outdir / 'process_maps.txt').write_text(Path(f'/proc/{target}/maps').read_text())
                    (args.outdir / 'thread_affinity.json').write_text(json.dumps({p.name: sorted(os.sched_getaffinity(int(p.name))) for p in Path(f'/proc/{target}/task').iterdir()}, indent=2))
                except PermissionError as error:
                    (args.outdir / 'maps_permission_error.txt').write_text(str(error))
                mapped = True
            previous, previous_ticks, previous_time = current, ticks, now
        except (FileNotFoundError, ProcessLookupError, StopIteration):
            pass
        time.sleep(1)
    code = proc.wait()
with (args.outdir / 'kernel_after.log').open('w') as f:
    subprocess.run(['dmesg'], stdout=f, stderr=subprocess.STDOUT)
(args.outdir / 'exit.json').write_text(json.dumps({'exit_code': code, 'elapsed_s': time.monotonic() - begin,
    'end_wall': datetime.datetime.now().astimezone().isoformat()}, indent=2))
print(json.dumps({'outdir': str(args.outdir), 'exit_code': code, 'elapsed_s': time.monotonic() - begin}))
raise SystemExit(code if code >= 0 else 128 - code)
