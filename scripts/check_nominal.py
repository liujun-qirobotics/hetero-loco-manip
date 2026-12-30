"""Six 5 s revolutions on flat ground. Compare with the pre-cleanup nominal run."""
import csv
import json
import math
import sys
from pathlib import Path

path = Path(sys.argv[1])
with path.open() as stream:
    rows = list(csv.DictReader(stream))
if len(rows) != 1550:
    raise SystemExit("Expected 50 warm-up and 1500 tracking samples")
for i, row in enumerate(rows):
    if (row["mode"] != ("warmup" if i < 50 else "helix")
            or row["experiment"] != "helix" or row["mpc_backend"] != "ocs2"
            or float(row["time"]) != i / 50 or int(row["shifted_warm_start"]) != int(i > 50)):
        raise SystemExit(f"Unexpected mode, timestamp or warm start at sample {i}")
    if not all(math.isfinite(float(v)) for k, v in row.items()
               if k not in ("mode", "experiment", "mpc_backend")):
        raise SystemExit(f"Nonfinite sample {i}")
active = rows[50:]
means = [sum(float(r["error"]) for r in active[j:j+250]) * 4 for j in range(0, 1500, 250)]
times = sorted(float(r["mpc_us"]) for r in active)
bound = max(float(r["horizon_bound_violation"]) for r in active)
defect = max(float(r["horizon_defect"]) for r in active)
report = json.dumps(dict(mean_mm=means, max_bound=bound, max_defect=defect,
                         p95_us=times[1424], over_20ms=sum(t > 20000 for t in times)), indent=2)
path.with_suffix(".json").write_text(report + "\n")
print(report)
if bound > 1e-5 or defect > 1e-5 or times[0] <= 0:
    raise SystemExit("Invalid solver diagnostics")
# 020ffc3, including the zero-error initial sample at t=1.00 s.
baseline = [15.5568, 10.9863, 12.1664, 13.0573, 12.0010, 12.3269]
if any(m > ref + 0.5 for m, ref in zip(means, baseline)):
    raise SystemExit("Mean tracking error regressed by more than 0.5 mm in a lap")
