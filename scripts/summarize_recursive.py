"""Per-transition prediction errors before the current sample updates the GP."""
import csv
from pathlib import Path
import sys
import numpy as np

root = Path(sys.argv[1])
a = np.genfromtxt(root/"recursive.csv", names=True, delimiter=",")
if len(a)!=749 or not np.array_equal(a["start_tick"],np.arange(510,8000,10)):
    raise ValueError("Incomplete recursive replay")
np.testing.assert_allclose(a["gamma"]+a["rho"],1,atol=1e-14,rtol=0)
if np.any(np.diff(a["trace_p"])>1e-14):
    raise ValueError("Covariance trace increased")
with (root/"recursive_summary.csv").open("w") as f:
    writer = csv.writer(f)
    writer.writerow(["window","axis","mean_gamma","nominal_rms","recursive_rms","unit"])
    for name,start,end in (("all",510,8000),("warmup",510,3000),("circle1",3000,5500),("circle2",5500,8000)):
        rows = a[(a["start_tick"]>=start)&(a["start_tick"]<end)]
        for j,axis in enumerate(("x","y","z","yaw","pitch","roll")):
            rms = [1000*np.sqrt(np.mean(rows[f"{prefix}{j}"]**2)) for prefix in ("d","e")]
            writer.writerow([name,axis,rows["gamma"].mean(),*rms,"mm" if j<3 else "mrad"])
