#!/usr/bin/env python3
"""Analyze real auto-aim vision + EKF + MPC + gimbal feedback JSONL logs."""
import argparse
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np
import yaml


def wrap_rad(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def wrap_deg(a, b):
    return wrap_rad(a - b) * 180.0 / math.pi


def pct(arr, q):
    return float(np.percentile(arr, q)) if len(arr) else float("nan")


def lag_scan_rms(t, actual, ref_u, lags):
    keep = (t > t[0] + 0.3) & (t < t[-1] - 0.3)
    if np.sum(keep) < 20:
        return float("nan"), float("nan")
    dt_gaps = np.diff(t)
    if np.any(dt_gaps > 0.15):
        # Evaluate only on continuous segments so linear interp doesn't bridge gaps.
        valid_mask = np.zeros_like(keep, dtype=bool)
        for i in np.where(keep)[0]:
            if i > 0 and i + 1 < len(t):
                if t[i] - t[i - 1] < 0.1 and t[i + 1] - t[i] < 0.1:
                    valid_mask[i] = True
        keep = valid_mask
    if np.sum(keep) < 20:
        return float("nan"), float("nan")
    best = min(
        (
            float(np.sqrt(np.mean(wrap_deg(actual[keep], np.interp(t[keep] - lag, t, ref_u)) ** 2))),
            float(lag * 1000.0),
        )
        for lag in lags
    )
    return best[1], best[0]


def summarize_ctrl_segment(label, rows, yaw_lim, pitch_lim):
    if len(rows) < 20:
        print(f"  [{label}] Too few samples ({len(rows)}), skipped.")
        return {}
    t = np.array([r["t"] for r in rows])
    fire_mask = np.array([r["fire"] == 1 for r in rows])
    fire_pct = float(np.mean(fire_mask) * 100.0)
    age = np.array([r["target_age_ms"] for r in rows])
    lags = np.arange(-0.100, 0.2001, 0.002)

    print(
        f"\n  [{label}] N={len(rows)}, span={t[-1]-t[0]:.2f}s, "
        f"target_age(p50/p95)={pct(age,50):.1f}/{pct(age,95):.1f} ms, fire%={fire_pct:.1f}%"
    )

    metrics = {"fire_pct": fire_pct}
    t_u = {}
    g_u = {}
    best_lags = {}
    ty_th = np.array([r["fire_yaw_thresh"] for r in rows])
    tp_th = np.array([r["fire_pitch_thresh"] for r in rows])

    for axis, limit in [("yaw", yaw_lim), ("pitch", pitch_lim)]:
        plan = np.array([r[f"plan_{axis}"] for r in rows])
        actual = np.array([r[f"gimbal_{axis}"] for r in rows])
        target = np.array([r[f"target_{axis}"] for r in rows])
        pvel = np.array([r[f"plan_{axis}_vel"] for r in rows])
        gvel = np.array([r[f"gimbal_{axis}_vel"] for r in rows])
        pacc = np.array([r[f"plan_{axis}_acc"] for r in rows])

        e_pt = wrap_deg(plan, target)
        e_gp = wrap_deg(actual, plan)
        e_gt = wrap_deg(actual, target)

        plan_u = np.unwrap(plan)
        actual_u = np.unwrap(actual)
        target_u = np.unwrap(target)
        t_u[axis] = target_u
        g_u[axis] = actual_u

        lag_ms, gp_aligned = lag_scan_rms(t, actual, plan_u, lags)
        best_lags[axis] = (lag_ms / 1000.0) if math.isfinite(lag_ms) else 0.0

        f_gt_rmse = float("nan")
        f_hit_pct = float("nan")
        if np.any(fire_mask):
            e_gt_f = np.abs(e_gt[fire_mask])
            th_deg = np.array([r[f"fire_{axis}_thresh"] for r in rows])[fire_mask] * 180.0 / math.pi
            f_gt_rmse = float(np.sqrt(np.mean(e_gt_f ** 2)))
            f_hit_pct = float(np.mean(e_gt_f < th_deg) * 100.0)

        gp_rmse = float(np.sqrt(np.mean(e_gp ** 2)))
        gp_p95 = float(np.percentile(np.abs(e_gp), 95))
        gp_max = float(np.max(np.abs(e_gp)))
        gp_bias = float(np.mean(e_gp))
        gt_rmse = float(np.sqrt(np.mean(e_gt ** 2)))
        gt_p95 = float(np.percentile(np.abs(e_gt), 95))
        pt_rmse = float(np.sqrt(np.mean(e_pt ** 2)))
        acc_p95 = float(np.percentile(np.abs(pacc), 95))
        acc_sat = float(np.mean(np.abs(pacc) >= 0.98 * limit) * 100.0)
        gv_max = float(np.max(np.abs(gvel)))
        pv_max = float(np.max(np.abs(pvel)))

        print(
            f"    {axis:<5}: pt_rmse={pt_rmse:.2f}° | gp_rmse={gp_rmse:.2f}° (p95={gp_p95:.2f}°, max={gp_max:.2f}°, bias={gp_bias:+.2f}°)"
            f" | gp_aligned={gp_aligned:.2f}° @ lag={lag_ms:.0f}ms"
        )
        print(
            f"           gt_rmse={gt_rmse:.2f}° (p95={gt_p95:.2f}°) | acc_p95={acc_p95:.1f}/{limit:.0f} sat={acc_sat:.1f}%"
            f" | gv/pv={gv_max:.2f}/{pv_max:.2f} rad/s | fire: gt_rmse={f_gt_rmse:.2f}° hit={f_hit_pct:.1f}%"
        )
        metrics[axis] = {
            "pt_rmse": pt_rmse,
            "gp_rmse": gp_rmse,
            "gp_aligned": gp_aligned,
            "gp_bias": gp_bias,
            "lag_ms": lag_ms,
            "gt_rmse": gt_rmse,
            "acc_p95": acc_p95,
            "acc_sat": acc_sat,
            "gv_max": gv_max,
            "pv_max": pv_max,
            "f_hit_pct": f_hit_pct,
        }

    both_hit = float("nan")
    lag_comp_both_hit = float("nan")
    if np.any(fire_mask):
        ey = np.abs(wrap_rad(g_u["yaw"] - t_u["yaw"]))
        ep = np.abs(wrap_rad(g_u["pitch"] - t_u["pitch"]))
        both_hit = float(np.mean((ey[fire_mask] < ty_th[fire_mask]) & (ep[fire_mask] < tp_th[fire_mask])) * 100.0)

        keep = (t > t[0] + 0.3) & (t < t[-1] - 0.3) & fire_mask
        if np.any(keep):
            gy_c = np.interp(t[keep] + best_lags["yaw"], t, g_u["yaw"])
            gp_c = np.interp(t[keep] + best_lags["pitch"], t, g_u["pitch"])
            ey_c = np.abs(wrap_rad(gy_c - t_u["yaw"][keep]))
            ep_c = np.abs(wrap_rad(gp_c - t_u["pitch"][keep]))
            lag_comp_both_hit = float(np.mean((ey_c < ty_th[keep]) & (ep_c < tp_th[keep])) * 100.0)

    print(f"    combined_fire: both_hit%={both_hit:.1f}%, lag_comp_both_hit%={lag_comp_both_hit:.1f}%")
    metrics["both_hit_pct"] = both_hit
    metrics["lag_comp_both_hit_pct"] = lag_comp_both_hit
    return metrics


def main():
    p = argparse.ArgumentParser()
    p.add_argument("jsonl", help="Path to auto_aim_feedback JSONL log")
    p.add_argument("--config", default="configs/rk3588_sentry.yaml", help="YAML config path")
    p.add_argument("--skip", type=float, default=1.0, help="Warmup seconds to skip for ctrl metrics")
    args = p.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text())
    yaw_lim = float(cfg.get("max_yaw_acc", 55.0))
    pitch_lim = float(cfg.get("max_pitch_acc", 20.0))
    hi_delay = float(cfg.get("high_speed_delay_time", 0.03))
    lo_delay = float(cfg.get("low_speed_delay_time", 0.03))

    rows = [json.loads(line) for line in Path(args.jsonl).read_text().splitlines() if line.strip()]
    vis = [r for r in rows if r.get("kind") == "vision"]
    ctrl = [r for r in rows if r.get("kind") == "ctrl"]

    print(f"=== CONFIG SUMMARY ({args.config}) ===")
    print(
        f"  max_yaw_acc={yaw_lim}, Q_yaw={cfg.get('Q_yaw')}, max_pitch_acc={pitch_lim}, "
        f"Q_pitch={cfg.get('Q_pitch')}, delay(hi/lo)={hi_delay}/{lo_delay}s"
    )

    print("\n=== 1. VISION PIPELINE HEALTH ===")
    if not vis:
        print("  No vision records found.")
    else:
        vt = np.array([r["t"] for r in vis])
        span = max(1e-6, float(vt[-1] - vt[0]))
        dts = np.array([r["frame_dt_ms"] for r in vis if r["frame_dt_ms"] > 0])
        det = np.array([r["detect_ms"] for r in vis])
        trk = np.array([r["track_ms"] for r in vis])
        age = np.array([r["img_age_ms"] for r in vis])
        det_rate = float(np.mean([r["armor_count"] > 0 for r in vis]) * 100.0)
        states = Counter(r["state"] for r in vis)
        fps_med = 1000.0 / float(np.median(dts)) if len(dts) else float("nan")
        fps_mean = len(vis) / span
        print(
            f"  frames={len(vis)}, duration={span:.2f}s, fps(med/mean)={fps_med:.1f}/{fps_mean:.1f} Hz, "
            f"armor_detect_rate={det_rate:.1f}%"
        )
        print(
            f"  detect_ms(p50/p95)={pct(det,50):.2f}/{pct(det,95):.2f}, "
            f"track_ms(p50/p95)={pct(trk,50):.2f}/{pct(trk,95):.2f}, "
            f"img_age_ms(p50/p95)={pct(age,50):.2f}/{pct(age,95):.2f}"
        )
        print(f"  tracker_states={dict(states)}")

    print("\n=== 2. EKF & MOTION STATS ===")
    ekf_rows = [r for r in vis if r.get("has_target") == 1]
    stat_vis = []
    mov_vis = []
    if not ekf_rows:
        print("  No active EKF target frames.")
    else:
        dists = np.array([math.hypot(r["ekf_x"], r["ekf_y"]) for r in ekf_rows])
        ws = np.array([abs(r["ekf_w"]) for r in ekf_rows])
        spds = np.array([math.hypot(r["ekf_vx"], r["ekf_vy"]) for r in ekf_rows])
        rs = np.array([r["ekf_r"] for r in ekf_rows])
        print(
            f"  has_target_frames={len(ekf_rows)}/{len(vis)}, dist(p50)={pct(dists,50):.2f}m, "
            f"|w|(p50/p95/std)={pct(ws,50):.2f}/{pct(ws,95):.2f}/{np.std(ws):.2f} rad/s, "
            f"speed(p50/p95)={pct(spds,50):.2f}/{pct(spds,95):.2f} m/s, r(p50)={pct(rs,50):.3f}m"
        )
        stat_vis = [r for r in ekf_rows if abs(r["ekf_w"]) <= 1.0 and math.hypot(r["ekf_vx"], r["ekf_vy"]) <= 0.3]
        mov_vis = [r for r in ekf_rows if abs(r["ekf_w"]) > 1.0 or math.hypot(r["ekf_vx"], r["ekf_vy"]) > 0.3]
        print(f"  segment_split: stationary/slow={len(stat_vis)} frames, moving/spin={len(mov_vis)} frames")

    print("\n=== 3. CAMERA-IN-THE-LOOP BORE ERROR (obs_gimbal during tracking) ===")
    obs_rows = [r for r in vis if r.get("obs_valid") == 1 and r.get("state") == "tracking"]
    if not obs_rows:
        print("  No valid tracking observations.")
    else:
        for seg_name, subset in [
            ("ALL", obs_rows),
            ("STATIONARY", [r for r in obs_rows if r.get("has_target") == 1 and abs(r["ekf_w"]) <= 1.0 and math.hypot(r["ekf_vx"], r["ekf_vy"]) <= 0.3]),
            ("MOVING", [r for r in obs_rows if r.get("has_target") == 1 and (abs(r["ekf_w"]) > 1.0 or math.hypot(r["ekf_vx"], r["ekf_vy"]) > 0.3)]),
        ]:
            if len(subset) < 10:
                continue
            gy = np.array([r["obs_gimbal_yaw"] for r in subset]) * 180.0 / math.pi
            gp = np.array([r["obs_gimbal_pitch"] for r in subset]) * 180.0 / math.pi
            print(
                f"  [{seg_name}] N={len(subset)}: bore_yaw(mean±std, p95|abs|)={np.mean(gy):+.2f}°±{np.std(gy):.2f}° ({pct(np.abs(gy),95):.2f}°), "
                f"bore_pitch={np.mean(gp):+.2f}°±{np.std(gp):.2f}° ({pct(np.abs(gp),95):.2f}°)"
            )

    print("\n=== 4. REAL MPC -> GIMBAL CLOSED-LOOP TRACKING ===")
    diag = []
    if not ctrl:
        print("  No ctrl records found.")
        diag.append("No control loop ticks recorded.")
    else:
        modes = sorted({r["feedback_mode"] for r in ctrl})
        cmd_fire_max = max(r["command_fire"] for r in ctrl)
        ctrl_frac = float(np.mean([r["control"] == 1 for r in ctrl]) * 100.0)
        print(f"  total_ctrl_records={len(ctrl)}, feedback_modes={modes}, control_active={ctrl_frac:.1f}%, cmd_fire_max={cmd_fire_max}")
        active = [r for r in ctrl if r["t"] >= args.skip and r["control"] == 1 and r["has_target"] == 1]
        if len(active) < 20:
            print(f"  Insufficient active tracking samples after skip={args.skip}s (N={len(active)}). Verify gimbal AUTO_AIM mode & target visibility.")
            if 1 not in modes:
                diag.append("Gimbal MCU never entered AUTO_AIM (mode=1); closed-loop response could not be measured.")
            if not obs_rows:
                diag.append("Main camera did not track an enemy armor continuously in view.")
        else:
            m_all = summarize_ctrl_segment("ALL_ACTIVE", active, yaw_lim, pitch_lim)
            stat_c = [r for r in active if abs(r["ekf_w"]) <= 1.0 and r["ekf_speed"] <= 0.3]
            mov_c = [r for r in active if abs(r["ekf_w"]) > 1.0 or r["ekf_speed"] > 0.3]
            m_stat = summarize_ctrl_segment("STATIONARY_SLOW", stat_c, yaw_lim, pitch_lim) if len(stat_c) >= 30 else {}
            m_mov = summarize_ctrl_segment("MOVING_SPIN", mov_c, yaw_lim, pitch_lim) if len(mov_c) >= 30 else {}

            if m_stat:
                yv_std = m_stat["yaw"]["gp_rmse"]
                pv_std = m_stat["pitch"]["gp_rmse"]
                if yv_std > 0.5 or m_stat["yaw"]["gv_max"] > 0.8:
                    diag.append(
                        f"Stationary/slow segment shows yaw jitter (gp_rmse={yv_std:.2f}°, gv_max={m_stat['yaw']['gv_max']:.2f} rad/s); "
                        f"consider lowering low_speed_delay_time (currently {lo_delay}s) or Q_yaw."
                    )
            ref_m = m_mov if m_mov else m_all
            y = ref_m.get("yaw", {})
            pi = ref_m.get("pitch", {})
            if y.get("acc_sat", 0.0) > 5.0:
                diag.append(f"Yaw acceleration saturates ({y['acc_sat']:.1f}% >= 98% of {yaw_lim}); raise max_yaw_acc or soften Q_yaw.")
            if y.get("gp_aligned", 0.0) > 0.6:
                diag.append(f"Yaw aligned tracking RMSE is {y['gp_aligned']:.2f}°; consider softer Q_yaw or check IMU/odom lag.")
            if y.get("lag_ms", 0.0) >= 15.0:
                diag.append(
                    f"Measured yaw closed-loop lag={y['lag_ms']:.0f} ms (high_speed_delay_time={hi_delay*1000:.0f} ms)."
                )
            if pi.get("gp_aligned", 0.0) > 0.55 or (pi.get("gv_max", 0.0) > 1.6 * max(0.1, pi.get("pv_max", 0.1))):
                diag.append(f"Pitch shows overshoot/ringing (gp_aligned={pi.get('gp_aligned',0):.2f}°); soften Q_pitch.")
            if abs(pi.get("gp_bias", 0.0)) > 0.25:
                diag.append(f"Pitch steady bias={pi['gp_bias']:+.2f}° relative to plan (check MCU gravity comp / pitch_offset).")

    if vis and pct(np.array([r["img_age_ms"] for r in vis]), 95) > 25.0:
        diag.append("Vision p95 image age exceeds 25 ms; inspect detector / USB / scheduling latency.")

    print("\n=== 5. EVIDENCE-BASED DIAGNOSIS ===")
    if not diag:
        print("  No abnormalities flagged in measured segments.")
    else:
        for i, item in enumerate(diag, 1):
            print(f"  {i}. {item}")


if __name__ == "__main__":
    main()
