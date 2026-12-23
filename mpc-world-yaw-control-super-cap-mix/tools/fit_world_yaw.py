"""Identify QDU-style j_yaw / yaw_k from measured RTT CSV. Requires NumPy.

Model (same terms as QDU-Robomaster/Gimbal Solve, in voltage units):
  voltage ≈ j_yaw * world_accel + yaw_k * joint_rate

PID residual is treated as noise for a first-pass inertia/damping fit.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load(path, voltage_limit):
    with Path(path).open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    if len(rows) < 200:
        raise ValueError("At least 200 measured rows are required")

    def column(name):
        return np.array([float(row[name]) for row in rows])

    raw_time = column("imu_ms").astype(np.uint32)
    delta = np.diff(raw_time).astype(np.uint32).astype(float) * 0.001
    if np.any(delta <= 0) or np.any(delta > 0.03):
        raise ValueError("Repeated/old IMU samples or gaps >30ms: record a continuous trace")
    t = np.r_[0, np.cumsum(delta)]
    rate = column("rate_mrad_s") * 0.001
    smooth = np.convolve(rate, np.ones(5) / 5, mode="same")
    acceleration = np.gradient(smooth, t)
    joint_rate = column("joint_rate_mrad_s") * 0.001
    voltage = column("voltage")
    good = (
        (column("pose_valid") == 1)
        & (column("tx_ok") == 1)
        & (column("limited") == 0)
        & (np.abs(voltage) < voltage_limit * 0.95)
        & (np.abs(joint_rate) > 0.05)
    )
    good[:5] = False
    good[-5:] = False
    features = np.column_stack((acceleration, joint_rate))
    if not np.all(np.isfinite(features)) or not np.all(np.isfinite(voltage)):
        raise ValueError("Non-finite measurement")
    x, y = features[good], voltage[good]
    if len(y) < 150 or min(np.sum(x[:, 1] > 0), np.sum(x[:, 1] < 0)) < 30:
        raise ValueError("Need unsaturated positive AND negative motion")
    if min(np.sum(x[:, 0] > 0.2), np.sum(x[:, 0] < -0.2)) < 20:
        raise ValueError("Need acceleration AND deceleration excitation")
    return x, y


def identify(x, y):
    condition = float(np.linalg.cond(x))
    coefficients, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
    if rank != 2 or condition > 1e5:
        raise ValueError("Insufficient independent excitation for j_yaw/yaw_k")
    if coefficients[0] <= 0:
        raise ValueError("Nonphysical j_yaw: check direction, axes and excitation")
    return coefficients


def validate(coefficients, x, y):
    rms = float(np.sqrt(np.mean((x @ coefficients - y) ** 2)))
    relative_rms = rms / max(float(np.sqrt(np.mean(y**2))), 1)
    if relative_rms > 0.20:
        raise ValueError(
            f"FF model validation error {relative_rms:.1%} >20%; cannot enable this model"
        )
    return {"rms_voltage_units": rms, "relative_rms": relative_rms}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("training")
    parser.add_argument("validation", help="Independent physical experiment, not the training trace")
    parser.add_argument("--voltage-limit", required=True, type=float)
    args = parser.parse_args()
    if Path(args.training).resolve() == Path(args.validation).resolve():
        raise ValueError("Training and validation must be independent traces")
    if not np.isfinite(args.voltage_limit) or args.voltage_limit <= 0:
        raise ValueError("Invalid voltage limit")
    x, y = load(args.training, args.voltage_limit)
    coefficients = identify(x, y)
    report = {
        "j_yaw": float(coefficients[0]),
        "yaw_k": float(coefficients[1]),
        "training": validate(coefficients, x, y),
    }
    xv, yv = load(args.validation, args.voltage_limit)
    report["independent_validation"] = validate(coefficients, xv, yv)
    report["calibrated"] = False  # PID gains still require measurement.
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
