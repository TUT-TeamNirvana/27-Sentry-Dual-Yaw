"""Record & plot lower-board chassis power bounds and SuperCap telemetry from RTT Channel 2."""
import argparse
import csv
from pathlib import Path
import socket
import statistics
import time

RAW_COLUMNS = (
    "tag", "t_ms", "cap_st", "cap_ok", "cap_fl", "cap_e", "cap_pct10",
    "cap_p10", "ref_ok", "ref_lim10", "buf", "plo10", "phi10", "pup10",
    "pmax10", "ppre10", "ppost10", "lim", "feas",
)

CSV_COLUMNS = (
    "t_s", "t_ms", "cap_st", "cap_ok", "cap_fl", "cap_e", "cap_pct",
    "cap_p_w", "ref_ok", "ref_lim_w", "buf_j", "plow_w", "phigh_w",
    "pupper_w", "pmax_w", "ppre_w", "ppost_w", "lim", "feas",
)


def parse_pw_line(line: str):
    """Parse one `PW,...` telemetry line into physical units, returning None on invalid lines."""
    fields = line.strip().split(",")
    if len(fields) != len(RAW_COLUMNS) or fields[0] != "PW":
        return None
    try:
        vals = [int(x) for x in fields[1:]]
    except ValueError:
        return None
    return {
        "t_ms": vals[0],
        "cap_st": vals[1],
        "cap_ok": vals[2],
        "cap_fl": vals[3],
        "cap_e": vals[4],
        "cap_pct": vals[5] / 10.0,
        "cap_p_w": vals[6] / 10.0,
        "ref_ok": vals[7],
        "ref_lim_w": vals[8] / 10.0,
        "buf_j": vals[9],
        "plow_w": vals[10] / 10.0,
        "phigh_w": vals[11] / 10.0,
        "pupper_w": vals[12] / 10.0,
        "pmax_w": vals[13] / 10.0,
        "ppre_w": vals[14] / 10.0,
        "ppost_w": vals[15] / 10.0,
        "lim": vals[16],
        "feas": vals[17],
    }


def capture_rows(host: str, port: int, seconds: float):
    """Connect to OpenOCD RTT TCP server on `port` and collect parsed PW rows for `seconds`."""
    if not 0 < seconds <= 3600:
        raise ValueError("seconds must be in (0, 3600]")
    rows = []
    pending = b""
    deadline = time.monotonic() + seconds
    with socket.create_connection((host, port), timeout=3.0) as conn:
        conn.settimeout(0.25)
        while time.monotonic() < deadline:
            try:
                data = conn.recv(8192)
            except socket.timeout:
                continue
            if not data:
                break
            pending += data
            if len(pending) > 65536:
                raise ValueError("RTT stream has no valid CSV line boundary")
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                row = parse_pw_line(line.decode("ascii", errors="replace"))
                if row is not None:
                    rows.append(row)
    if not rows:
        raise RuntimeError(
            f"No PW rows received on {host}:{port}; check lower-board firmware and RTT Ch 2"
        )
    t0 = rows[0]["t_ms"]
    for row in rows:
        row["t_s"] = round((row["t_ms"] - t0) / 1000.0, 3)
    return rows


def write_csv(rows, csv_path: Path):
    """Write physical-unit power telemetry rows to CSV."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)
        for r in rows:
            writer.writerow([r[col] for col in CSV_COLUMNS])


def plot_rows(rows, png_path: Path, show: bool):
    """Render two-panel Matplotlib visualization of power bounds and SuperCap capacity."""
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    t = [r["t_s"] for r in rows]
    plow = [r["plow_w"] for r in rows]
    phigh = [r["phigh_w"] for r in rows]
    pmax = [r["pmax_w"] for r in rows]
    ref_lim = [r["ref_lim_w"] for r in rows]
    cap_p = [r["cap_p_w"] for r in rows]
    ppre = [r["ppre_w"] for r in rows]
    ppost = [r["ppost_w"] for r in rows]
    cap_pct = [r["cap_pct"] for r in rows]
    buf_j = [r["buf_j"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True, gridspec_kw={"height_ratios": [1.3, 1.0]})

    ax1.fill_between(t, plow, phigh, color="#60a5fa", alpha=0.18, label="算法允许区间 [plow, phigh]")
    ax1.plot(t, phigh, color="#2563eb", linestyle=":", linewidth=1.2, label="能量环上限 phigh (W)")
    ax1.plot(t, plow, color="#1d4ed8", linestyle="-.", linewidth=1.1, label="能量环下限 plow (W)")
    ax1.plot(t, pmax, color="#f59e0b", linestyle="--", linewidth=1.6, label="最终限幅 pmax (W)")
    ax1.plot(t, ref_lim, color="#6b7280", linestyle=":", linewidth=1.2, label="裁判系统上限 ref_lim (W)")
    ax1.plot(t, cap_p, color="#ef4444", linewidth=1.8, label="超电实测功率 cap_p (W)")
    ax1.plot(t, ppre, color="#10b981", linewidth=1.4, alpha=0.85, label="模型预测功率 ppre (W)")
    ax1.plot(t, ppost, color="#8b5cf6", linewidth=1.2, alpha=0.85, label="限幅后功率 ppost (W)")

    lim_t = [r["t_s"] for r in rows if r["lim"]]
    lim_p = [r["ppost_w"] for r in rows if r["lim"]]
    if lim_t:
        ax1.scatter(lim_t, lim_p, color="#dc2626", s=22, zorder=5, label="触发限幅 lim=1")

    ax1.set_ylabel("功率 (W)")
    ax1.set_title("底盘功率算法上下限与超电实测功率 / 电容容量")
    ax1.grid(True, linestyle="--", alpha=0.3)
    ax1.legend(loc="upper right", ncol=2, fontsize=8)

    line_cap = ax2.plot(t, cap_pct, color="#0ea5e9", linewidth=1.9, label="超电电容容量 (%)")
    ax2.axhline(100.0 * 100.0 / 255.0, color="#ef4444", linestyle=":", linewidth=1.0, label="生存阈值 39.2% (raw=100)")
    ax2.axhline(230.0 * 100.0 / 255.0, color="#10b981", linestyle=":", linewidth=1.0, label="满容阈值 90.2% (raw=230)")
    ax2.set_ylabel("电容容量 (%)", color="#0ea5e9")
    ax2.set_ylim(-5, 108)
    ax2.set_xlabel("时间 (s)")
    ax2.grid(True, linestyle="--", alpha=0.3)

    ax2_r = ax2.twinx()
    line_buf = ax2_r.plot(t, buf_j, color="#f97316", linestyle="--", linewidth=1.4, label="裁判缓冲能量 (J)")
    ax2_r.set_ylabel("缓冲能量 (J)", color="#f97316")
    ax2_r.set_ylim(-2, 68)

    lines = line_cap + line_buf
    labels = [l.get_label() for l in lines]
    ax2.legend(lines, labels, loc="lower right", fontsize=8)

    fig.tight_layout()
    if png_path is not None:
        png_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(png_path, dpi=150)
    if show:
        plt.show()
    plt.close(fig)


def print_summary(rows):
    """Print concise summary statistics of captured Ch 2 rows."""
    dur = max(rows[-1]["t_s"] - rows[0]["t_s"], 1e-3)
    hz = len(rows) / dur
    states = sorted(set(r["cap_st"] for r in rows))
    flags = sorted(set(f"0x{r['cap_fl']:02X}" for r in rows))
    caps = [r["cap_pct"] for r in rows]
    cap_ps = [r["cap_p_w"] for r in rows]
    plows = [r["plow_w"] for r in rows]
    phighs = [r["phigh_w"] for r in rows]
    pmaxs = [r["pmax_w"] for r in rows]
    ppres = [r["ppre_w"] for r in rows]
    pposts = [r["ppost_w"] for r in rows]
    bufs = [r["buf_j"] for r in rows]
    lim_cnt = sum(1 for r in rows if r["lim"])
    print(f"samples={len(rows)} ({hz:.1f} Hz, {dur:.2f}s) | cap_st={states} cap_fl={flags}")
    print(f"cap_pct (%) : min={min(caps):.1f}, mean={statistics.mean(caps):.1f}, max={max(caps):.1f}")
    print(f"cap_p   (W) : min={min(cap_ps):.1f}, mean={statistics.mean(cap_ps):.1f}, max={max(cap_ps):.1f}")
    print(f"plow    (W) : min={min(plows):.1f}, mean={statistics.mean(plows):.1f}, max={max(plows):.1f}")
    print(f"phigh   (W) : min={min(phighs):.1f}, mean={statistics.mean(phighs):.1f}, max={max(phighs):.1f}")
    print(f"pmax    (W) : min={min(pmaxs):.1f}, mean={statistics.mean(pmaxs):.1f}, max={max(pmaxs):.1f}")
    print(f"ppre    (W) : min={min(ppres):.1f}, mean={statistics.mean(ppres):.1f}, max={max(ppres):.1f}")
    print(f"ppost   (W) : min={min(pposts):.1f}, mean={statistics.mean(pposts):.1f}, max={max(pposts):.1f}")
    print(f"buf     (J) : min={min(bufs)}, max={max(bufs)} | lim==1: {lim_cnt}/{len(rows)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9092)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--csv", default="power_rtt.csv")
    parser.add_argument("--png", default="power_rtt.png")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    rows = capture_rows(args.host, args.port, args.seconds)
    csv_path = Path(args.csv) if args.csv else None
    png_path = Path(args.png) if args.png else None
    if csv_path is not None:
        write_csv(rows, csv_path)
    if png_path is not None or args.show:
        plot_rows(rows, png_path, args.show)
    print_summary(rows)


if __name__ == "__main__":
    main()
