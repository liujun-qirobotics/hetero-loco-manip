#!/usr/bin/env python3
"""Plot world-frame TCP tracking from a completed helix experiment."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("csv", type=Path)
args = parser.parse_args()
with args.csv.open() as stream:
    rows = [row for row in csv.DictReader(stream) if row["mode"] == "helix"]
if len(rows) not in (750, 1500):
    parser.error("Expected three or six complete revolutions sampled at 50 Hz")

def column(key):
    return np.array([float(row[key]) for row in rows])

time = column("time") - float(rows[0]["time"])
fig = plt.figure(figsize=(11, 4.5), layout="constrained")
space = fig.add_subplot(121, projection="3d")
for prefix, label, color in [("ref", "Reference", "#d27828"), ("tcp", "Measured", "#267895")]:
    space.plot(*(column(f"{prefix}_{axis}") for axis in "xyz"), label=label, color=color)
space.set(xlabel="World X (m)", ylabel="Y (m)", zlabel="Z (m)", title="Go2 + Piper TCP")
space.legend()
series = fig.add_subplot(122)
series.plot(time, 1000 * column("error"), color="#267895", linewidth=1)
series.axvspan(0, 5, color="gray", alpha=0.15, label="Warm-up revolution")
series.axhline(10, color="#d27828", linestyle="--", label="10 mm")
series.set(xlabel="Time on helix (s)", ylabel="3D position error (mm)", title="World-frame tracking error")
series.legend()
destination = args.csv.with_suffix(".png")
fig.savefig(destination, dpi=160)
print(destination)
