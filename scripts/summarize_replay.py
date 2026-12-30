"""Summarize causal replay, using recorded world forces to verify windows."""
import csv
import sys
from pathlib import Path
import numpy as np

root = Path(sys.argv[1])
ticks = np.arange(510,8000,10)
pulses = [(ticks>=t)&(ticks<t+250) for t in (2000,4000,6000)]
during = np.any(pulses,axis=0)
for trial in ("quiet","push","moving","home"):
    with (root/f"{trial}.csv").open() as f:
        rows = list(csv.DictReader(f))
    if len(rows)!=800 or any(r["mpc_backend"]!="ocs2" for r in rows):
        raise ValueError("incomplete or non-OCS2 run")
    force = np.array([[float(rows[t//10][k]) for k in ("fx","fy","fz")] for t in ticks])
    np.testing.assert_array_equal(force,100*np.array(pulses).T*(trial=="push"))
    if trial in ("quiet","push"):
        data = np.loadtxt(root/f"{trial}.csv.transitions.csv",delimiter=",",skiprows=1)
        if trial=="quiet":
            before=data[ticks<2000]
        else:
            np.testing.assert_array_equal(before,data[ticks<2000])

groups={}
with (root/"scores.csv").open() as f:
    reader=csv.reader(f)
    next(reader)
    for name,cfg,*values in reader:
        groups.setdefault((name,cfg),[]).append(list(map(float,values)))
if len(groups)!=28:
    raise ValueError("missing parameter cases")
with (root/"summary.csv").open("w") as f:
    writer=csv.writer(f)
    writer.writerow(["trial","setting","window","n","mean_gamma","rho_gt_half","nis_median",
                     "update_ratio","nom_mm","gp_mm","nom_mrad","gp_mrad"])
    for (name,cfg),values in groups.items():
        a=np.array(values)
        np.testing.assert_array_equal(a[:,0],ticks)
        np.testing.assert_allclose(a[:,1]+a[:,2],1,rtol=0,atol=1e-14)
        if not np.isfinite(a).all():
            raise ValueError("nonfinite replay")
        if name in ("quiet","push"):
            windows={"matched":during,**dict(zip("XYZ",pulses)),
                     "after":np.any([(ticks>=t)&(ticks<t+500) for t in (2250,4250,6250)],axis=0)}
        else:
            windows={"scored":ticks>=3000}
        for label,mask in windows.items():
            b=a[mask]
            # First six numeric columns are tick, rho, gamma, NIS, step and full step.
            rms=[1000*np.sqrt(np.mean(np.sum(b[:,i:i+6:2]**2,axis=1))) for i in (6,7,12,13)]
            writer.writerow([name,cfg,label,len(b),b[:,2].mean(),int((b[:,1]>.5).sum()),
                             np.median(b[:,3]),b[:,4].sum()/b[:,5].sum(),*rms])
