"""Exercise the real planner_test through an isolated pseudo-serial peer; no hardware IO."""
import json, os, select, struct, subprocess, termios, time
from pathlib import Path
import yaml
ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent

def crc(data):
    value = 0xffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value

results = []
for mode in (0, 1):
    master, slave = os.openpty()
    config = yaml.safe_load((OUT / 'baseline.yaml').read_text())
    config['com_port'] = os.ttyname(slave)
    config['serial_reconnect_timeout_s'] = 1
    cfg = OUT / ('pty_mode%d.yaml' % mode)
    cfg.write_text(yaml.safe_dump(config))
    record = OUT / ('pty_mode%d.jsonl' % mode)
    log = OUT / ('pty_mode%d.log' % mode)
    packet = struct.pack('<2sB9fH', b'SP', mode, 1, 0, 0, 0, 0, 0, 0, 0, 24, 0)
    packet += struct.pack('<H', crc(packet))
    with log.open('w') as stream:
        command = [str(ROOT/'build/rk3588-unified/planner_test'), str(cfg), '--duration=0.5',
                   '--w=0.5', '--port=19870', '--output='+str(record)]
        proc = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        buf = b''
        modes = []
        deadline = time.monotonic() + 6
        try:
            while proc.poll() is None and time.monotonic() < deadline:
                os.write(master, packet)
                ready, _, _ = select.select([master], [], [], .002)
                if ready:
                    buf += os.read(master, 8192)
                while len(buf) >= 37:
                    index = buf.find(b'SP')
                    if index < 0:
                        buf = buf[-1:]
                        break
                    buf = buf[index:]
                    if len(buf) < 37:
                        break
                    candidate = buf[:37]
                    if crc(candidate[:35]) != struct.unpack('<H', candidate[35:])[0]:
                        buf = buf[1:]
                        continue
                    modes.append(candidate[2])
                    buf = buf[37:]
            if proc.poll() is None:
                proc.kill()
                raise AssertionError('bounded run did not exit')
            assert proc.wait() == 0, log
            rows = [json.loads(line) for line in record.read_text().splitlines()]
            assert len(rows) > 5, len(rows)
            assert modes and all(m in (0, 1) for m in modes), modes
            assert modes[-1] == 0, 'missing stop command'
            if mode == 0:
                assert set(modes) == {0}
                assert all(row['control'] == 0 for row in rows)
            else:
                assert 1 in modes
                assert any(row['control'] == 1 for row in rows)
            assert all(row['command_fire'] == 0 for row in rows)
            results.append({'input_mode': mode, 'exit': proc.returncode,
                            'output_modes': sorted(set(modes)), 'frames': len(modes),
                            'record_rows': len(rows), 'no_fire_verified_on_wire': True})
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            os.close(master)
            os.close(slave)
(OUT/'no_fire_verification.json').write_text(json.dumps(results, indent=2)+'\n')
print(json.dumps(results))
