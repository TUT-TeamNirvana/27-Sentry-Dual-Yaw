"""RTT通道1 -> TCP -> 带参数的CSV；可选Tk实时曲线，或离线计算误差统计。
不向开发板发送控制命令，不自动修改PID。只需Python标准库。
"""
import argparse
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import select
import socket
import statistics
import struct
import time
import zlib

FRAME_V1 = struct.Struct('<IHBBIII4B49fI')
FRAME_V2 = struct.Struct('<IHBBIII4B64fI')
FRAME_V3 = struct.Struct('<IHBBIII4B76fI')
FRAME = struct.Struct('<IHBBIII4B100fI')
BASE = ['sequence', 't_ms', 'device_dropped', 'mode', 'armed', 'stop_reason', 'limited']
FLOATS = ['vx_ref_mps', 'vy_ref_mps', 'wz_command_rad_s', 'yaw_requested_rad_s', 'yaw_measured_rad_s']
WHEEL = ['target_rad_s', 'raw_rad_s', 'filtered_rad_s', 'current_raw', 'p_raw', 'i_raw', 'd_raw',
         'ff_raw', 'kp', 'ki', 'kd']
FLOATS += [f'w{wheel}_{name}' for wheel in range(1, 5) for name in WHEEL]
OUTER = ['heading_target_rad', 'heading_actual_rad', 'heading_error_rad', 'yaw_correction_rad_s',
         'yaw_integral_rad_s', 'heading_hold', 'imu_ready', 'yaw_enabled', 'yaw_kp', 'yaw_ki',
         'yaw_correction_max_rad_s', 'heading_kp', 'heading_rate_max_rad_s', 'heading_rate_rad_s', 'yaw_limited']
FILTER = ["kf_enabled", "kf_q", "kf_r", "kf_p0"] + [f"w{i}_kf_{k}" for i in range(1, 5) for k in ["gain", "variance"]]
BODY_FILTER = ['body_kf_enabled','body_kf_q','body_kf_r','body_kf_p0',
               'body_vx_kf_gain','body_vx_kf_variance','body_vy_kf_gain','body_vy_kf_variance',
               'body_kf_period_ms','body_kf_scope','body_kf_reserved0','body_kf_reserved1']
BODY = ['body_target_vx', 'body_target_vy', 'body_target_wz', 'body_raw_vx', 'body_raw_vy', 'body_raw_wz',
        'body_filtered_vx', 'body_filtered_vy', 'body_filtered_wz', 'body_correction_vx', 'body_correction_vy',
        'body_kp', 'body_ki', 'body_max_out', 'body_max_iout', 'body_filter_alpha', 'body_period_ms', 'body_enabled',
        'body_vx_p', 'body_vx_i', 'body_vy_p', 'body_vy_i', 'body_limited', 'body_valid']
FLOATS_V5 = FLOATS + OUTER + BODY_FILTER + BODY
FLOATS += OUTER + FILTER + BODY
FIELDS = ['pc_elapsed_s', 'device_elapsed_s', 'capture_epoch'] + BASE + FLOATS + BODY_FILTER


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0
        self.missing = 0
        self.resets = 0
        self.previous_sequence = None
        self.previous_tick = None
        self.elapsed_ms = 0

    def feed(self, data):
        self.buffer.extend(data)
        rows = []
        while True:
            start = self.buffer.find(b'PID1')
            if start < 0:
                self.buffer[:] = self.buffer[-3:]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 8:
                break
            size, version, wheels = struct.unpack_from('<HBB', self.buffer, 4)
            layout = {1: FRAME_V1, 2: FRAME_V2, 3: FRAME_V3, 4: FRAME, 5: FRAME}.get(version)
            if layout is None or size != layout.size or wheels != 4:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            frame = bytes(self.buffer[:size])
            values = layout.unpack(frame)
            if zlib.crc32(frame[:-4]) != values[-1]:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            del self.buffer[:size]
            sequence = values[4]
            if self.previous_sequence is not None:
                gap = (sequence - self.previous_sequence) & 0xFFFFFFFF
                if gap > 0x80000000:
                    self.resets += 1
                elif gap > 1:
                    self.missing += gap - 1
            self.previous_sequence = sequence
            row = dict(zip(BASE + (FLOATS_V5 if version==5 else FLOATS), values[4:-1]))
            for key in OUTER + FILTER + BODY + BODY_FILTER:
                row.setdefault(key, math.nan) # v1没有外环数据，不能当作零误差
            tick = row['t_ms']
            if self.previous_tick is not None:
                delta = (tick - self.previous_tick) & 0xFFFFFFFF
                if delta < 0x80000000:
                    self.elapsed_ms += delta
            self.previous_tick = tick
            row['device_elapsed_s'] = self.elapsed_ms / 1000
            row['capture_epoch'] = self.resets
            rows.append(row)
        return rows


def analyze(path, wheel, view="wheel"):
    prefix = f'w{wheel}_'
    valid = []
    with open(path, newline='', encoding='utf-8-sig') as source:
        for row in csv.DictReader(source):
            try:
                r = {key: float(value) for key, value in row.items()}
                if r['armed'] == 1 and all(math.isfinite(r[prefix + name]) for name in WHEEL):
                    valid.append(r)
            except (ValueError, KeyError, TypeError):
                continue
    if not valid:
        return {'error': '没有有效的已解锁电机数据；先记录遥控运行日志。'}
    if view == 'body':
        rows = [r for r in valid if r.get('body_enabled') == 1 and r.get('body_valid') == 1]
        if not rows: return {'error': '无有效车体外环数据，需要v4固件。'}
        result = {'samples': len(rows), 'unit': 'm/s',
                  'gains_kp_ki': sorted({(r['body_kp'], r['body_ki']) for r in rows}),
                  'limited_fraction': sum(r['body_limited'] != 0 for r in rows)/len(rows),
                  'note': '反馈来自轮速反算，不是独立的地面实际速度，打滑时会失真。'}
        for axis in ['vx', 'vy']:
            errors = [r['body_target_'+axis] - r['body_filtered_'+axis] for r in rows]
            result[axis+'_mae'] = statistics.mean(map(abs, errors))
            result[axis+'_raw_mae'] = statistics.mean(abs(r['body_target_'+axis]-r['body_raw_'+axis]) for r in rows)
        kf_rows=[r for r in rows if math.isfinite(r.get('body_kf_q',math.nan))]
        if kf_rows:
            result['body_kf_q_r_p0_period_ms']=sorted({(r['body_kf_q'],r['body_kf_r'],r['body_kf_p0'],r['body_kf_period_ms']) for r in kf_rows})
        return result
    if view != 'wheel':
        outer = [r for r in valid if r.get('imu_ready') == 1 and r.get('yaw_enabled') == 1
                 and (view != 'heading' or r.get('heading_hold') == 1)]
        if not outer:
            return {'error': '无有效外环数据：需要v2固件、IMU有效，航向环还需进入保持状态。'}
        errors = [(r['yaw_requested_rad_s'] - r['yaw_measured_rad_s']) if view == 'yaw'
                  else r['heading_error_rad'] for r in outer]
        factor = 1 if view == 'yaw' else 180 / math.pi
        return {'loop': view, 'samples': len(outer), 'unit': 'rad/s' if view == 'yaw' else 'deg',
                'mean_error': statistics.mean(errors) * factor,
                'mae': statistics.mean(map(abs, errors)) * factor,
                'rmse': math.sqrt(statistics.mean(e*e for e in errors)) * factor,
                'gains_yaw_kp_ki_heading_kp': sorted({(r['yaw_kp'], r['yaw_ki'], r['heading_kp']) for r in outer}),
                'limited_fraction': sum(r['yaw_limited'] != 0 for r in outer) / len(outer),
                'note': '先检查轮速跟踪、限幅和目标变化；不可仅根据RMSE自动加大增益。'}
    errors = [r[prefix + 'target_rad_s'] - r[prefix + 'raw_rad_s'] for r in valid]
    gains = sorted({(r[prefix + 'kp'], r[prefix + 'ki'], r[prefix + 'kd']) for r in valid})
    rpm = 60 / (2 * math.pi)
    return {
        'wheel': wheel, 'armed_samples': len(valid), 'pid_values_kp_ki_kd': gains,
        'mean_error_rpm': statistics.mean(errors) * rpm,
        'mean_absolute_error_rpm': statistics.mean(map(abs, errors)) * rpm,
        'rmse_rpm': math.sqrt(statistics.mean(e * e for e in errors)) * rpm,
        'wheel_current_saturation_fraction': sum(abs(r[prefix + 'current_raw']) >= 15999 for r in valid) / len(valid),
        'any_output_limited_fraction': sum(r['limited'] != 0 for r in valid) / len(valid),
        'note': '统计包含加减速过程；需要结合曲线区分跟踪滞后、稳态误差和振荡，不能仅凭RMSE自动推荐PID。',
    }


class LivePlot:
    def __init__(self, wheel, view="wheel"):
        import tkinter as tk
        self.root = tk.Tk()
        self.root.title(f'Chassis RTT PID - wheel {wheel}')
        self.canvas = tk.Canvas(self.root, width=960, height=600, bg='white')
        self.canvas.pack(fill='both', expand=True)
        self.rows = deque(maxlen=600)
        self.prefix = f'w{wheel}_' if view == 'wheel' else ''
        self.view = view
        self.root.title(f'Chassis RTT - {view} (wheel {wheel})')
        self.closed = False
        self.root.protocol('WM_DELETE_WINDOW', self.close)

    def close(self):
        self.closed = True
        self.root.destroy()

    def draw(self):
        c = self.canvas
        c.delete('all')
        width, height = max(c.winfo_width(), 400), max(c.winfo_height(), 300)
        rows = list(self.rows)
        panels = [
            (0, ['target_rad_s', 'raw_rad_s', 'filtered_rad_s'], [60/(2*math.pi)]*3, ['#e62960', '#7044cc', '#168dcc'], 'Target red / raw purple / PID feedback blue, rotor rpm'),
            (1, ['current_raw', 'ff_raw'], [1, 1], ['#00a678', '#ed9700'], 'Current command (green) / feedforward (orange), raw units')]
        if self.view == 'yaw':
            rows = [dict(r, **{key: r[key] if r['imu_ready'] == 1 and r['yaw_enabled'] == 1 and r['armed'] == 1 else math.nan
                             for key in ['yaw_requested_rad_s', 'yaw_measured_rad_s', 'yaw_correction_rad_s', 'yaw_integral_rad_s']}) for r in rows]
            panels = [(0, ['yaw_requested_rad_s', 'yaw_measured_rad_s', 'wz_command_rad_s'], [1, 1, 1], ['#e62960', '#7044cc', '#2878c8'], 'Yaw rate target / IMU / corrected command, rad/s'),
                      (1, ['yaw_correction_rad_s', 'yaw_integral_rad_s'], [1, 1], ['#00a678', '#ed9700'], 'PI correction / integral, rad/s')]
        elif self.view == 'heading':
            rows = [dict(r, heading_plot_target=r['heading_actual_rad'] + r['heading_error_rad']
                         if r['heading_hold'] == 1 and r['imu_ready'] == 1 and r['armed'] == 1 else math.nan,
                         heading_plot_actual=r['heading_actual_rad'] if r['heading_hold'] == 1 and r['imu_ready'] == 1 and r['armed'] == 1 else math.nan,
                         heading_plot_error=r['heading_error_rad'] if r['heading_hold'] == 1 and r['imu_ready'] == 1 and r['armed'] == 1 else math.nan,
                         heading_plot_rate=r['heading_rate_rad_s'] if r['heading_hold'] == 1 and r['imu_ready'] == 1 and r['armed'] == 1 else math.nan) for r in rows]
            panels = [(0, ['heading_plot_target', 'heading_plot_actual'], [180/math.pi]*2, ['#e62960', '#7044cc'], 'Held heading target / actual, deg (only while holding)'),
                      (1, ['heading_plot_error'], [180/math.pi], ['#00a678'], 'Shortest heading error, deg'),
                      (2, ['heading_plot_rate'], [1], ['#ed9700'], 'Heading outer-loop rate command, rad/s')]
        if self.view == 'body':
            rows = [dict(r, **{key: r[key] if r.get('body_valid') == 1 and r['armed'] == 1 else math.nan
                              for key in BODY if key.startswith(('body_target_', 'body_raw_', 'body_filtered_', 'body_correction_'))}) for r in rows]
            panels = [(0, ['body_target_vx', 'body_raw_vx', 'body_filtered_vx'], [1]*3, ['#e62960','#7044cc','#168dcc'], 'Vx target red / wheel estimate purple / filtered blue, m/s'),
                      (1, ['body_target_vy', 'body_raw_vy', 'body_filtered_vy'], [1]*3, ['#e62960','#7044cc','#168dcc'], 'Vy target red / wheel estimate purple / filtered blue, m/s'),
                      (2, ['body_correction_vx', 'body_correction_vy'], [1,1], ['#00a678','#ed9700'], 'Outer PI correction: Vx green / Vy orange, m/s')]
        for section, keys, factors, colors, label in panels:
            top, bottom = 35 + section * height / len(panels), (section + 1) * height / len(panels) - 25
            c.create_text(65, top-15, anchor='w', text=label)
            c.create_rectangle(65, top, width-20, bottom, outline='#bbb')
            if len(rows) < 2:
                continue
            series = [[r[self.prefix + key] * factor for r in rows] for key, factor in zip(keys, factors)]
            values = [v for data in series for v in data if math.isfinite(v)]
            if not values:
                continue
            low, high = min(0, min(values)), max(0, max(values))
            margin = max((high-low) * .1, 1 if self.view == 'wheel' else .01)
            low, high = low-margin, high+margin
            c.create_text(60, top, anchor='e', text=f'{high:.3g}')
            c.create_text(60, bottom, anchor='e', text=f'{low:.3g}')
            first, last = rows[0]['device_elapsed_s'], rows[-1]['device_elapsed_s']
            for data, color in zip(series, colors):
                points = []
                for row, value in zip(rows, data):
                    if math.isfinite(value):
                        points.extend((65 + (width-85)*(row['device_elapsed_s']-first)/max(last-first, .001),
                                       bottom-(bottom-top)*(value-low)/(high-low)))
                    else:
                        if len(points) >= 4:
                            c.create_line(*points, fill=color, width=1.5)
                        points = []
                if len(points) >= 4:
                    c.create_line(*points, fill=color, width=1.5)
        self.root.update_idletasks()
        self.root.update()


def capture(args):
    path = Path(args.output or ('logs/pid_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv'))
    path.parent.mkdir(parents=True, exist_ok=True)
    decoder = Decoder()
    plot = LivePlot(args.wheel, args.view) if args.plot else None
    start = time.monotonic()
    last_report = start
    count = 0
    # x模式防止覆盖先前实测日志；只接收TCP，不向RTT下行发送任何字节。
    with socket.create_connection((args.host, args.port), timeout=5) as connection, path.open('x', newline='', encoding='utf-8') as output:
        connection.setblocking(False)
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        print(f'Connected to {args.host}:{args.port}; CSV: {path.resolve()}', flush=True)
        try:
            while args.duration == 0 or time.monotonic() - start < args.duration:
                if plot and plot.closed:
                    break
                ready, _, _ = select.select([connection], [], [], .02)
                if ready:
                    data = connection.recv(65536)
                    if not data:
                        break
                    for row in decoder.feed(data):
                        row['pc_elapsed_s'] = round(time.monotonic() - start, 6)
                        writer.writerow(row)
                        count += 1
                        if plot:
                            plot.rows.append(row)
                if plot:
                    plot.draw()
                now = time.monotonic()
                if now - last_report >= 1:
                    output.flush()
                    print(f'frames={count} missing={decoder.missing} bad_crc={decoder.bad_crc} resets={decoder.resets}', flush=True)
                    if count == 0:
                        print('No PID1 frames: confirm the new firmware and RTT up-channel 1.', flush=True)
                    last_report = now
        except KeyboardInterrupt:
            pass
        finally:
            if plot and not plot.closed:
                plot.close()
    print(f'Saved {count} frames: {path.resolve()}')
    return 0 if count else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9091)
    parser.add_argument('--duration', type=float, default=60, help='seconds; 0 means until Ctrl+C/window close')
    parser.add_argument('--output', help='CSV path; existing files are never overwritten')
    parser.add_argument('--plot', action='store_true', help='Tk live plot (red target / purple actual)')
    parser.add_argument('--wheel', type=int, choices=range(1, 5), default=1)
    parser.add_argument('--view', choices=['wheel', 'yaw', 'heading', 'body'], default='wheel', help='plot/analysis selection; CSV includes all loops')
    parser.add_argument('--analyze', metavar='CSV', help='analyze an existing capture instead of connecting')
    args = parser.parse_args()
    if args.duration < 0:
        parser.error('duration must be non-negative')
    if args.analyze:
        print(json.dumps(analyze(args.analyze, args.wheel, args.view), ensure_ascii=False, indent=2))
        return 0
    try:
        return capture(args)
    except (OSError, ImportError) as error:
        print(f'Capture failed: {error}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
