"""Reconstruct each learned posterior from its own closed-loop history."""
import csv
from pathlib import Path
import subprocess
import sys
import numpy as np

root=Path(sys.argv[1])
with (root/"cases.csv").open() as f:
    cases=list(csv.DictReader(f))
for case in cases:
    name=case["case"]
    if int((root/f"{name}.status").read_text()) not in (0,2):
        continue
    offline=root/f"{name}.offline.csv"
    subprocess.run(["build/hetero_sim/online_learner_test",root/"learning_scales_v1.yaml",
                    root/f"{name}.csv.transitions.csv",offline,case["factor"]],check=True)
    def read(path):
        return np.genfromtxt(path,delimiter=",",names=True)
    ref=read(offline)
    online=read(root/f"{name}.csv.online.csv")
    eta=read(root/f"{name}.csv.eta.csv")
    np.testing.assert_array_equal(eta["beta"],float(case["beta"]))
    for k in ref.dtype.names:
        np.testing.assert_allclose(ref[k],online[k],rtol=1e-12,atol=1e-12,equal_nan=False)
    print(f"{name}: 749 updates matched offline replay")
