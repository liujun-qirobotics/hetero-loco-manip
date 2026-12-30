"""Validate 3B-2 sidecar files independently of the C++ dynamics."""
import csv
import hashlib
import math
from pathlib import Path
import sys
import yaml

root = Path(sys.argv[1])
cfg = yaml.safe_load((root / "paper_nominal.yaml").read_text())
dt = .02
digests = set()
peak = 0.


def compare(a, b, tol=1e-12):
    if not math.isclose(a, b, abs_tol=tol, rel_tol=tol):
        raise ValueError(f"{path} tick {tick}: {a} != {b}")


for n in range(1, 4):
    path = root / f"{n}.csv.transitions.csv"
    digests.add(hashlib.sha256(path.read_bytes()).digest())
    with (root / f"{n}.csv").open() as f:
        trace = list(csv.DictReader(f))
    previous = None
    count = 0
    with path.open() as f:
        for count, row in enumerate(csv.DictReader(f), 1):
            tick = 500 + count * 10
            if len(row) != 500 or not all(math.isfinite(float(v)) for v in row.values()):
                raise ValueError(f"invalid sample at {tick}")
            compare(int(row["start_tick"]), tick)
            compare(int(row["end_tick"]), tick+10)

            def read(name, size):
                return [float(row[f"{name}{i}"]) for i in range(size)]

            x, u, o = read("x", 12), read("u", 9), read("o", 447)
            y, label = read("next", 12), read("d", 6)
            if previous is not None:
                last_y, last_u = previous
                for a, b in zip(x, last_y):
                    compare(a, b)
                for j, scale in enumerate((.5, 1., 1.)):
                    compare(o[84+j], last_u[j]*scale, 1e-7)
            previous = y, u
            actual = trace[tick//10]
            for key, v in zip(("x","y","z","pitch","roll","vx_cmd","vy_cmd","wz_cmd"),
                              x[:3]+x[4:6]+u[:3]):
                if format(v, ".6g") != actual[key]:
                    compare(v, float(actual[key]), 5e-6)
            c, s = math.cos(x[3]), math.sin(x[3])
            rate = [c*u[0]-s*u[1], s*u[0]+c*u[1],
                    (cfg["height_m"]-x[2])/cfg["tau_height_s"], u[2],
                    (cfg["pitch_rad"]-x[4])/cfg["tau_pitch_s"], -x[5]/cfg["tau_roll_s"]] + u[3:]
            for i, prediction in enumerate(read("nominal", 12)):
                expected = x[i]+dt*rate[i]
                compare(prediction, expected)
                if i < 6:
                    d = y[i]-expected
                    if i >= 3:
                        d = math.atan2(math.sin(d), math.cos(d))
                    compare(label[i], d)
                    peak = max(peak, abs(label[i]-d))
    if count != 749:
        raise ValueError(f"{path}: expected 749 samples, got {count}")
if len(digests) != 1:
    raise ValueError("nonrepeatable transition data")
print(f"3 x 749 identical transitions, max label difference {peak:.3g}")
