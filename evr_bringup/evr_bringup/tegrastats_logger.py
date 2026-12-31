#!/usr/bin/env python3
"""Runs tegrastats, keeps the raw output (tegrastats.log) and writes a CSV as it goes
(tegrastats.csv). Stops cleanly on Ctrl+C. No ROS dependency.

The tegrastats format changes with the board and the JetPack version: missing fields
give an empty cell and do not crash the logger (e.g. EMC_FREQ does not exist
in the output of the tested Orin NX: emc_pct stays empty).
Temperatures and powers are the instantaneous values (the first value of "x/y" or "x/y/z").
"""
import argparse
import csv
import os
import re
import shlex
import signal
import subprocess
import sys
import time
from datetime import datetime

COLUMNS = ["time_iso", "t_rel_s", "ram_used_mb", "ram_total_mb", "swap_used_mb",
           "cpu_mean_pct", "cpu_max_pct", "cpu_active_cores", "cpu_freq_mhz_mean", "gpu_pct", "emc_pct",
           "temp_cpu_c", "temp_gpu_c", "temp_tj_c",
           "power_in_mw", "power_cpu_gpu_cv_mw", "power_soc_mw"]

_RAM = re.compile(r"RAM (\d+)/(\d+)MB")
_SWAP = re.compile(r"SWAP (\d+)/(\d+)MB")
_CPU = re.compile(r"CPU \[([^\]]*)\]")
_GPU = re.compile(r"GR3D_FREQ (\d+)%")
_EMC = re.compile(r"EMC_FREQ (\d+)%")
_TEMP = re.compile(r"\b(cpu|gpu|tj)@(-?\d+(?:\.\d+)?)C")
_PWR = [re.compile(r"VDD_IN (\d+)mW"), re.compile(r"POM_5V_IN (\d+)/\d+")]
_PWR_CPU_GPU_CV = re.compile(r"VDD_CPU_GPU_CV (\d+)mW")
_PWR_SOC = re.compile(r"VDD_SOC (\d+)mW")


def parse_line(line):
    """One tegrastats line -> dict (None values when a field is missing)."""
    d = {}
    m = _RAM.search(line)
    if m:
        d["ram_used_mb"], d["ram_total_mb"] = int(m.group(1)), int(m.group(2))
    m = _SWAP.search(line)
    if m:
        d["swap_used_mb"] = int(m.group(1))
    m = _CPU.search(line)
    if m:
        loads, freqs = [], []
        for core in m.group(1).split(","):
            core = core.strip()
            if core and core != "off":
                try:
                    loads.append(int(core.split("%")[0]))
                    if "@" in core:
                        freqs.append(int(core.split("@")[1]))
                except ValueError:
                    pass
        if freqs:
            d["cpu_freq_mhz_mean"] = round(sum(freqs) / len(freqs))
        if loads:
            d["cpu_mean_pct"] = round(sum(loads) / len(loads), 1)
            d["cpu_max_pct"] = max(loads)
            d["cpu_active_cores"] = len(loads)
    m = _GPU.search(line)
    if m:
        d["gpu_pct"] = int(m.group(1))
    m = _EMC.search(line)
    if m:
        d["emc_pct"] = int(m.group(1))
    for name, val in _TEMP.findall(line):
        d["temp_%s_c" % name] = float(val)
    for rx in _PWR:
        m = rx.search(line)
        if m:
            d["power_in_mw"] = int(m.group(1))
            break
    m = _PWR_CPU_GPU_CV.search(line)
    if m:
        d["power_cpu_gpu_cv_mw"] = int(m.group(1))
    m = _PWR_SOC.search(line)
    if m:
        d["power_soc_mw"] = int(m.group(1))
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.expanduser("~/evr_runs/run"), help="run folder")
    ap.add_argument("--interval-ms", type=int, default=1000)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after N seconds (0 = until Ctrl+C). E.g. 60 for an idle measurement")
    ap.add_argument("--cmd", default="tegrastats", help='e.g. "sudo tegrastats" if permissions are missing')
    args, _unknown = ap.parse_known_args()      # ignore the arguments added by ros2 launch

    os.makedirs(args.out, exist_ok=True)
    cmd = shlex.split(args.cmd) + ["--interval", str(args.interval_ms)]
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    except FileNotFoundError:
        sys.exit("[tegrastats_logger] tegrastats not found: this logger must run on the Jetson.")

    stop = {"flag": False}

    def _stop(*_):
        stop["flag"] = True
        proc.terminate()

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    t0 = time.time()
    n = 0
    with open(os.path.join(args.out, "tegrastats.log"), "w") as raw, \
         open(os.path.join(args.out, "tegrastats.csv"), "w", newline="") as fcsv:
        w = csv.DictWriter(fcsv, fieldnames=COLUMNS)
        w.writeheader()
        for line in proc.stdout:
            raw.write(line)
            raw.flush()
            row = parse_line(line)
            if not row:
                print("[tegrastats_logger] unrecognized line: " + line.strip(), flush=True)
                continue
            row["time_iso"] = datetime.now().isoformat(timespec="seconds")
            row["t_rel_s"] = round(time.time() - t0, 1)
            w.writerow(row)
            fcsv.flush()
            n += 1
            if args.duration > 0 and time.time() - t0 >= args.duration:
                proc.terminate()
                break
    code = proc.wait()
    print(f"[tegrastats_logger] done: {n} lines in {args.out} (code {code})", flush=True)


if __name__ == "__main__":
    main()
