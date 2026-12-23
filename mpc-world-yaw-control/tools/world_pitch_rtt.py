"""Record Pitch IMU-outer CSV from RTT channel 2 (tag WP); never writes to the board."""
import argparse
import csv
import socket
import time
from pathlib import Path

COLUMNS = (
    "tag,t_ms,status,tracking,limited,imu_cmd,"
    "manual_ref_mrad,ref_mrad,imu_pitch_mrad,imu_err_mrad,"
    "imu_rate_mrad_s,rate_ref_mrad_s,rate_cmd_mrad_s,"
    "joint_mrad,stick_rate_mrad_s,torque_ff_mNm"
).split(",")


def record(host, port, seconds, output):
    if not 0 < seconds <= 3600:
        raise ValueError("seconds must be in (0,3600]")
    count = 0
    pending = b""
    deadline = time.monotonic() + seconds
    with socket.create_connection((host, port), timeout=2) as connection:
        connection.settimeout(0.25)
        with Path(output).open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(COLUMNS)
            while time.monotonic() < deadline:
                try:
                    data = connection.recv(8192)
                except socket.timeout:
                    continue
                if not data:
                    break
                pending += data
                if len(pending) > 65536:
                    raise ValueError("RTT stream has no valid CSV line boundary")
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    fields = line.decode("ascii", errors="replace").strip().split(",")
                    if len(fields) != len(COLUMNS) or fields[0] != "WP":
                        continue
                    try:
                        list(map(int, fields[1:]))
                    except ValueError:
                        continue
                    writer.writerow(fields)
                    count += 1
    if count == 0:
        raise RuntimeError(
            "No world-pitch rows: check Gimbal-Vision-Debug and RTT channel 2"
        )
    print(f"Recorded {count} rows to {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9092)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    record(args.host, args.port, args.seconds, args.output)
