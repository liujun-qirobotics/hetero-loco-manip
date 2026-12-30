#!/usr/bin/env python3
"""Summarize a campaign including censored runs, without pooling failed trajectories."""
import csv
import sys
from pathlib import Path
from statistics import mean

root = Path(sys.argv[1])
print("| 任务 | 安装 x (m) | 方法 | 完整计分段 TCP 均值 (mm) | 创新 RMS (m/s) | 结果 |")
print("|---|---:|---|---:|---:|---|")
for key, status in csv.reader((root / "status.csv").open()):
    with (root / (key + ".csv")).open() as stream:
        rows = list(csv.DictReader(stream))
    first = rows[0]
    static = first["experiment"] == "disturbance"
    time_start = 1 if static else 6
    samples = [row for row in rows if float(row["time"]) >= time_start]
    if len(samples) == (750 if static else 500):
        error = f"{1000 * mean(float(x['error']) for x in samples):.2f}"
        rms = f"{mean(float(x['innovation_norm'])**2 for x in samples)**0.5:.3f}"
    else:
        error = rms = "—"
    result = { "0": "通过", "1": "中止", "2": "未达标" }[status]
    print(f"| {first['experiment']} | {first['mount_x_m']} | {first['residual_model']} | {error} | {rms} | {result} |")
