"""Check three independent home helix runs against the frozen nominal trace."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

out = Path(sys.argv[1])


def digest(data):
    return hashlib.sha256(data).hexdigest()


def require(condition, message):
    if not condition:
        raise SystemExit(f"{out}: {message}")


def evaluate(n):
    with (out / f"{n}.csv").open() as f:
        rows = list(csv.DictReader(f))
    require(len(rows) == 800, f"run {n}: incomplete trace")
    trace = hashlib.sha256()
    for i, row in enumerate(rows):
        require(row["mode"] == ("warmup" if i < 50 else "helix")
                and row["experiment"] == "helix" and row["mpc_backend"] == "ocs2"
                and row["residual_model"] == "nominal", f"unexpected mode at {i}")
        for key, value in row.items():
            if key not in ("mode", "experiment", "mpc_backend", "residual_model"):
                require(math.isfinite(float(value)), f"nonfinite {key} at {i}")
        require(float(row["time"]) == i / 50 and int(row["shifted_warm_start"]) == int(i > 50),
                f"unexpected time or warm start at {i}")
        trace.update(json.dumps({k: v for k, v in row.items() if k != "mpc_us"},
                                sort_keys=True).encode())
    active = rows[50:]
    times = sorted(float(r["mpc_us"]) for r in active)
    means = [sum(float(r["error"]) for r in active[j:j+250]) * 4 for j in (250, 500)]
    status = int((out / f"{n}.status").read_text())
    require(status in (0,2), "incomplete helix")
    return dict(trace=trace.hexdigest(), mean_mm=means, complete=True,
                max_bound=max(float(r["horizon_bound_violation"]) for r in active),
                max_defect=max(float(r["horizon_defect"]) for r in active),
                min_us=times[0], p95_us=times[math.ceil(.95*len(times))-1],
                max_us=times[-1], misses=sum(t > 20000 for t in times))


runs = [evaluate(n) for n in range(1, 4)]
report = json.dumps(runs, indent=2)
(out / "summary.json").write_text(report + "\n")
print(report)
require(len({r["trace"] for r in runs}) == 1, "nonrepeatable trace")
require(all(r["min_us"] > 0 and not r["misses"] and r["max_bound"] <= 1e-5
            and r["max_defect"] <= 1e-5 for r in runs), "timing or feasibility failure")
lock = {k: digest((out / k).read_bytes()) for k in ("assets.sha256", "nominal.yaml")}
lock.update(trace=runs[0]["trace"], mean_mm=[round(m, 5) for m in runs[0]["mean_mm"]])
(out / "baseline.json").write_text(json.dumps(lock, indent=2) + "\n")
expected = Path(__file__).resolve().parents[1] / "docs/baselines/nominal.json"
require(expected.exists() and json.loads(expected.read_text()) == lock, "baseline mismatch")
print("Nominal regression passed.")
