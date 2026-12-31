"""Check measured TCP excursions from a completed Phase 5 run."""
import json
import sys
import numpy as np

with open(sys.argv[1]) as file:
    data = json.load(file)
trace = data["grasp_trace"]
def trajectory(stage):
    points = np.array([row[2:5] for row in trace if row[0] == stage])
    if len(points) < 20 or not np.isfinite(points).all():
        raise ValueError(stage)
    return 1000 * points

pre = trajectory("pre")
metrics = {
    "pre_retreat_mm": pre[0, 0] - min(pre[:, 0]),
    "pre_max_sample_step_mm": max(np.linalg.norm(np.diff(pre, axis=0), axis=1)),
}
for name in ("lower", "close", "lift"):
    points = trajectory(name)
    metrics[name + "_x_range_mm"] = np.ptp(points[:, 0])
    dz = np.diff(points[:, 2])
    metrics[name + "_vertical_reversal_mm"] = (sum(abs(dz)) - abs(sum(dz))) / 2
print(json.dumps(metrics, indent=2))
if metrics["pre_retreat_mm"] > 40 or metrics["pre_max_sample_step_mm"] > 12:
    raise SystemExit("Excessive pre-grasp motion")
