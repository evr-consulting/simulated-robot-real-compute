#!/usr/bin/env python3
"""Plots the Jetson load during a run and computes a metrics table.

Inputs (in the run folder): tegrastats.csv (required), events.csv and speed.csv (optional).
Outputs: plot.png, metrics.json, metrics.md in the run folder (or --out).

Run on the workstation (or on the Jetson): python3 plot_run.py ~/evr_runs/latest
With an idle reference: python3 plot_run.py ~/evr_runs/latest --baseline ~/evr_runs/baseline_idle
Dependencies: matplotlib, numpy.
"""
import argparse
import csv
import json
import os
from datetime import datetime

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# metric -> (CSV column, label, unit)
METRICS = [
    ("cpu_mean_pct", "CPU load (mean of cores)", "%"),
    ("cpu_max_pct", "CPU busiest core", "%"),
    ("gpu_pct", "GPU load", "%"),
    ("ram_used_mb", "RAM used", "MiB"),
    ("temp_tj_c", "Junction temperature", "C"),
    ("power_in_mw", "Total input power", "mW"),
]


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def col(rows, name):
    out = []
    for r in rows:
        try:
            out.append(float(r[name]))
        except (KeyError, ValueError, TypeError):
            out.append(np.nan)
    return np.array(out)


def load_run(run_dir):
    rows = read_csv(os.path.join(run_dir, "tegrastats.csv"))
    if not rows:
        raise SystemExit("tegrastats.csv is empty: %s" % run_dir)
    t_wall = np.array([datetime.fromisoformat(r["time_iso"]).timestamp() for r in rows])
    t0 = t_wall[0]
    run = {"t": t_wall - t0, "rows": rows, "t0": t0, "events": [], "speed": None}
    ev = os.path.join(run_dir, "events.csv")
    if os.path.exists(ev):
        run["events"] = [(float(r["t_epoch"]) - t0, r["event"]) for r in read_csv(ev)]
    sp = os.path.join(run_dir, "speed.csv")
    if os.path.exists(sp):
        srows = read_csv(sp)
        if srows:
            run["speed"] = (np.array([float(r["t_epoch"]) - t0 for r in srows]),
                            np.array([float(r["speed_mps"]) for r in srows]))
            if "sim_time_s" in srows[0] and srows[0]["sim_time_s"] not in ("", None):
                run["sim"] = (run["speed"][0], np.array([float(r["sim_time_s"]) for r in srows]))
                run["rtf"] = real_time_factor(*run["sim"])
    return run


def real_time_factor(t_wall, t_sim, window_s=10.0):
    """Real-time factor: elapsed simulated time / elapsed real time, over a sliding window.
    1.0 = simulation in real time; < 1 = simulation slower than real time."""
    out = np.full(len(t_wall), np.nan)
    j = 0
    for i in range(len(t_wall)):
        while j + 1 < len(t_wall) and t_wall[j + 1] - t_wall[i] <= window_s:
            j += 1
        dt = t_wall[j] - t_wall[i]
        ds = t_sim[j] - t_sim[i]
        if dt >= window_s * 0.5 and ds >= 0:
            out[i] = ds / dt
    return out


def stats(values):
    v = values[~np.isnan(values)]
    if v.size == 0:
        return None
    return {"mean": float(v.mean()), "p95": float(np.percentile(v, 95)), "max": float(v.max()), "n": int(v.size)}


MIN_SLOPE_WINDOW_S = 120.0     # below this, a RAM slope is meaningless (startup, scatter)
WARMUP_S = 60.0                # the first minute of a phase is ignored (data structures filling up)


def slope_per_min(t, y):
    ok = ~np.isnan(y)
    if ok.sum() < 3 or (t[ok].max() - t[ok].min()) < MIN_SLOPE_WINDOW_S:
        return None
    return float(np.polyfit(t[ok], y[ok], 1)[0] * 60.0)


def phases(run):
    """Time windows (s): mapping_idle (before motion), moving, after (once the motion has stopped)."""
    ev = {name: t for t, name in run["events"]}
    end = float(run["t"][-1])
    t_in = ev.get("run_start", 0.0)
    t_ms = ev.get("motion_start")
    t_me = ev.get("motion_stop")
    out = {"whole_run": (max(t_in, 0.0), end)}
    if t_ms is not None:
        out["before_motion"] = (max(t_in, 0.0), t_ms)
        out["moving"] = (t_ms, t_me if t_me is not None else end)
    return out


def compute_table(run, baseline=None):
    table = {}
    ph = phases(run)
    for pname, (a, b) in ph.items():
        sel = (run["t"] >= a) & (run["t"] <= b)
        if sel.sum() < 2:
            continue
        entry = {"duration_s": round(b - a, 1)}
        for key, label, unit in METRICS:
            y = col(run["rows"], key)[sel]
            s = stats(y)
            if s:
                entry[key] = s
        if "rtf" in run:
            rsel = (run["speed"][0] >= a) & (run["speed"][0] <= b)
            s_rtf = stats(run["rtf"][rsel])
            if s_rtf:
                entry["real_time_factor"] = s_rtf
        sel_s = sel & (run["t"] >= a + WARMUP_S) if pname != "before_motion" else sel
        entry["ram_growth_mb_per_min"] = slope_per_min(run["t"][sel_s], col(run["rows"], "ram_used_mb")[sel_s])
        # slope over the last third of the phase: shows whether the RAM has levelled off
        a3 = b - (b - a) / 3.0
        sel3 = (run["t"] >= a3) & (run["t"] <= b)
        entry["ram_growth_last_third_mb_per_min"] = (slope_per_min(run["t"][sel3], col(run["rows"], "ram_used_mb")[sel3])
                                                     if pname != "before_motion" else None)
        table[pname] = entry
    if baseline is not None:
        entry = {"duration_s": round(float(baseline["t"][-1]), 1)}
        for key, label, unit in METRICS:
            s = stats(col(baseline["rows"], key))
            if s:
                entry[key] = s
        entry["ram_growth_mb_per_min"] = slope_per_min(baseline["t"], col(baseline["rows"], "ram_used_mb"))
        table["baseline_idle"] = entry
    return table


def table_markdown(table):
    names = [n for n in ("baseline_idle", "before_motion", "moving", "whole_run") if n in table]
    lines = ["| Metric | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    lines.append("| Duration (s) | " + " | ".join(str(table[n]["duration_s"]) for n in names) + " |")
    for key, label, unit in METRICS:
        cells = []
        for n in names:
            s = table[n].get(key)
            cells.append("%.1f / %.1f / %.1f" % (s["mean"], s["p95"], s["max"]) if s else "-")
        lines.append("| %s [%s] mean / p95 / max | %s |" % (label, unit, " | ".join(cells)))
    if any("real_time_factor" in table[n] for n in names):
        cells = []
        for n in names:
            s = table[n].get("real_time_factor")
            cells.append("%.2f / %.2f / %.2f" % (s["mean"], s["p95"], s["max"]) if s else "-")
        lines.append("| Simulator real-time factor mean / p95 / max | " + " | ".join(cells) + " |")
    cells = []
    for n in names:
        g = table[n].get("ram_growth_mb_per_min")
        cells.append("-" if g is None else "%+.1f" % g)
    lines.append("| RAM growth after warm-up [MiB/min] (needs >= 3 min) | " + " | ".join(cells) + " |")
    cells = []
    for n in names:
        g = table[n].get("ram_growth_last_third_mb_per_min")
        cells.append("-" if g is None else "%+.1f" % g)
    lines.append("| RAM growth, last third of the phase [MiB/min] (plateau check, needs >= 6 min) | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def make_plot(run, table, path, title):
    n = 5 + (1 if run["speed"] is not None else 0) + (1 if "rtf" in run else 0)
    fig, axes = plt.subplots(n, 1, figsize=(11, 2.0 * n + 1), sharex=True)
    t = run["t"]
    ph = phases(run)
    cpu_max = col(run["rows"], "cpu_max_pct")

    def shade(ax):
        if "before_motion" in ph:
            ax.axvspan(*ph["before_motion"], color="0.5", alpha=0.10, lw=0)
        if "moving" in ph:
            ax.axvspan(*ph["moving"], color="tab:blue", alpha=0.08, lw=0)
        for te, name in run["events"]:
            if name in ("run_start", "first_odom", "first_map", "motion_start", "motion_stop", "stop"):
                ax.axvline(te, color="0.35", lw=0.8, ls=":")

    i = 0
    ax = axes[i]; i += 1
    ax.plot(t, col(run["rows"], "cpu_mean_pct"), color="tab:blue", label="mean")
    ax.plot(t, cpu_max, color="tab:blue", alpha=0.35, lw=0.8, label="busiest core")
    ax.set_ylabel("CPU [%]"); ax.set_ylim(0, 100); ax.legend(loc="upper right", ncol=2, fontsize=8)
    shade(ax)
    for key, label, unit in METRICS[1:]:
        if key == "cpu_max_pct":          # already drawn on the first panel
            continue
        ax = axes[i]; i += 1
        ax.plot(t, col(run["rows"], key), color="tab:blue")
        if key == "temp_tj_c":
            ax.plot(t, col(run["rows"], "temp_cpu_c"), color="tab:orange", lw=0.9, label="CPU")
            ax.legend(loc="upper right", fontsize=8)
        ax.set_ylabel("%s [%s]" % (label.split(" (")[0], unit))
        if key == "gpu_pct":
            ax.set_ylim(-3, 100)
        shade(ax)
    if run["speed"] is not None:
        ax = axes[i]
        ax.plot(run["speed"][0], run["speed"][1], color="tab:green")
        ax.set_ylabel("Speed [m/s]")
        shade(ax)
    if "rtf" in run:
        ax = axes[i + (1 if run["speed"] is not None else 0)]
        ax.plot(run["sim"][0], run["rtf"], color="tab:red")
        ax.axhline(1.0, color="0.4", lw=0.8, ls="--")
        ax.set_ylabel("Sim real-time\nfactor")
        ax.set_ylim(0, max(1.2, float(np.nanmax(run["rtf"])) * 1.1))
        shade(ax)
    # event names on the first plot
    top = axes[0]
    k = 0
    for te, name in sorted(run["events"]):
        if name in ("first_map", "motion_start", "motion_stop"):
            top.text(te, 103 + 9 * (k % 2), name.replace("_", " "), fontsize=7, ha="left", va="bottom")
            k += 1
    axes[-1].set_xlabel("Time since first tegrastats sample [s]")
    fig.suptitle(title, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--baseline", help="folder of an idle measurement (tegrastats_logger --duration 60)")
    ap.add_argument("--out", help="output folder (default: the run folder)")
    ap.add_argument("--title", default=None)
    a = ap.parse_args()
    run_dir = os.path.expanduser(a.run_dir)
    out = os.path.expanduser(a.out) if a.out else run_dir
    os.makedirs(out, exist_ok=True)
    run = load_run(run_dir)
    base = load_run(os.path.expanduser(a.baseline)) if a.baseline else None
    table = compute_table(run, base)
    make_plot(run, table, os.path.join(out, "plot.png"), a.title or "Jetson load during mapping (%s)" % os.path.basename(os.path.realpath(run_dir)))
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump(table, f, indent=2)
    md = table_markdown(table)
    with open(os.path.join(out, "metrics.md"), "w") as f:
        f.write(md)
    print(md)
    print("Written: plot.png, metrics.json, metrics.md in", out)


if __name__ == "__main__":
    main()
