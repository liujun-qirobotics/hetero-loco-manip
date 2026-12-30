#!/usr/bin/env python3
"""Summarize independently reset velocity steps in the current heading frame."""
import csv
import sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1])
results = []
for path in sorted(root.glob("*.csv")):
    if path.name == "summary.csv":
        continue
    data = np.genfromtxt(path, delimiter=",", names=True)
    if len(data) != 401 or not np.allclose(data["time"], np.arange(401)*.02+1):
        raise ValueError(f"Incomplete trial: {path}")
    yaw = np.unwrap(data["yaw"])
    dx, dy = np.diff(data["x"]), np.diff(data["y"])
    c, s = np.cos(yaw[:-1]), np.sin(yaw[:-1])
    velocity = np.array([c*dx+s*dy, -s*dx+c*dy, np.diff(yaw)])/.02
    command = np.array([data[name][100] for name in ("vx_cmd","vy_cmd","wz_cmd")])
    axis = int(np.argmax(abs(command)))
    measured = velocity[axis]
    row = dict(posture=path.stem.split("-")[0], axis=("vx","vy","wz")[axis],
               command=command[axis], early_mean=measured[100:125].mean(),
               steady_mean=measured[200:300].mean(), stop_mean=measured[300:325].mean())
    for horizon in ("20ms","1s"):
        for key in ("base_m","angle_rad","tcp_m"):
            field = f"{key}_{horizon}"
            # Both endpoints of every scored window fall within [3,7] s.
            samples = data[field][101 if horizon=="20ms" else 150:301]
            if not np.isfinite(samples).all():
                raise ValueError(f"Missing predictions in {path}")
            row[field] = samples.mean()
    results.append(row)
if len({(r["posture"], r["axis"], r["command"]) for r in results}) != 12:
    raise ValueError("Expected 12 different velocity trials")
with (root/"summary.csv").open("w") as stream:
    writer = csv.DictWriter(stream,fieldnames=results[0])
    writer.writeheader()
    writer.writerows(results)
for r in results:
    print(r["posture"],r["axis"],r["command"],*(round(r[k],5) for k in
          ("steady_mean","base_m_20ms","base_m_1s","angle_rad_1s","tcp_m_1s")))
