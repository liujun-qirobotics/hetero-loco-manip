#!/usr/bin/env python3
"""Fit discrete Euler relaxation on the measured local return after each pulse."""
import csv
import sys
import numpy as np

with open(sys.argv[1]) as stream:
    rows = list(csv.DictReader(stream))
if not rows or rows[-1]["experiment"] != "calibrate" or float(rows[-1]["time"]) < 16.9:
    raise ValueError("Expected a complete calibrate experiment")
time = np.array([float(row["time"]) for row in rows])
for name, onset in [("z", 5), ("pitch", 9), ("roll", 13)]:
    values = np.array([float(row[name]) for row in rows])
    equilibrium = values[(time >= onset - 1) & (time < onset)].mean()
    release = np.flatnonzero((time >= onset + .10) & (time <= onset + .30))
    peak = release[np.argmax(abs(values[release] - equilibrium))]
    measured = values[peak:peak + 26]
    tau = np.linspace(.021, 2, 4000)
    predictions = equilibrium + (measured[0] - equilibrium) * (1 - .02 / tau[:, None]) ** np.arange(len(measured))
    rms = np.sqrt(np.mean((predictions - measured) ** 2, axis=1))
    i = np.argmin(rms)
    print(f"{name}: equilibrium={equilibrium:.7f}, tau_s={tau[i]:.7f}, response_RMSE={rms[i]:.7f}")
