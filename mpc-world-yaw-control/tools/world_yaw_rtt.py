"""Record the firmware's standard CSV RTT channel 2; never writes to the board."""
import argparse
import csv
import socket
import time
from pathlib import Path

COLUMNS = ("tag,t_ms,imu_ms,mode,status,frame,age_ms,limited,pose_valid,tx_ok,"
           "yaw_mrad,rate_mrad_s,pitch_mrad,joint_mrad,joint_rate_mrad_s,"
           "mpc_angle_mrad,mpc_rate_mrad_s,mpc_accel_mrad_s2,ref_angle_mrad,"
           "world_rate_target_mrad_s,relative_rate_target_mrad_s,damping_ff,"
           "inertia_ff,voltage,big_target_mrad,big_feedback_mrad").split(",")


def record(host, port, seconds, output):
    if not 0 < seconds <= 3600:
        raise ValueError("seconds must be in (0,3600]")
    count = 0
    pending = b""
    deadline = time.monotonic() + seconds
    with socket.create_connection((host, port), timeout=2) as connection:
        connection.settimeout(0.25)
        # Refuse to overwrite an earlier measurement.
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
                    if len(fields) != len(COLUMNS) or fields[0] != "WY":
                        continue
                    try:
                        list(map(int, fields[1:]))
                    except ValueError:
                        continue
                    writer.writerow(fields)
                    count += 1
    if count == 0:
        raise RuntimeError("No world-yaw rows: check upper-board vision firmware and RTT channel 2")
    print(f"Recorded {count} rows to {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9092)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    record(args.host, args.port, args.seconds, args.output)
