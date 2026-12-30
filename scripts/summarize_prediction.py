"""Causal multi-step prediction on the two scoring revolutions."""
from pathlib import Path
import sys
import csv
import numpy as np

root = Path(sys.argv[1])
def read(path):
    a = np.genfromtxt(root/path, delimiter=",",names=True)
    if not all(np.isfinite(a[k]).all() for k in a.dtype.names):
        raise ValueError(path)
    return a

a=read("prediction_windows.csv")
summary=[]
for n,factor in enumerate((1,4,16),1):
    online=read(f"{n}.csv.online.csv")
    eta=read(f"{n}.csv.eta.csv")
    eta=eta[(eta["node"]==0)&(eta["tick"]>=3000)&(eta["tick"]<8000)]
    online=online[online["start_tick"]>=3000]
    np.testing.assert_array_equal(eta["beta"],1.)
    for steps in (1,5,25,50):
        rows=a[(a["factor"]==factor)&(a["steps"]==steps)]
        np.testing.assert_array_equal(rows["tick"],np.arange(3000,8010-10*steps,10))
        if steps==1:
            # Compare the first correction against independently logged online
            # innovations and the gate from the final SQP trajectory.
            np.testing.assert_array_equal(online["start_tick"],rows["tick"])
            np.testing.assert_array_equal(eta["tick"],rows["tick"])
            for j in range(6):
                ref=eta["eta"]*(online[f"d{j}"]-online[f"e{j}"])
                np.testing.assert_allclose(rows[f"delta{j}"],ref,atol=1e-10,rtol=0)
        row=dict(factor=factor,ms=20*steps,windows=len(rows))
        for key in ("pos","angle","tcp"):
            baseline=a[(a["factor"]==1)&(a["steps"]==steps)]
            np.testing.assert_array_equal(rows["nom_"+key],baseline["nom_"+key])
            for method in ("nom","gp"):
                field=method+"_"+key
                row[field]=1000*np.sqrt(np.mean(rows[field]**2))
            row[key+"_improvement_pct"]=100*(1-row["gp_"+key]/row["nom_"+key])
        # e = measured - nominal, c = learned - nominal. Recover e.c from three squared norms.
        c2=sum(rows[f"delta{j}"]**2 for j in range(3))
        e2=rows["nom_pos"]**2
        dot=(e2+c2-rows["gp_pos"]**2)/2
        row["correction_rms_mm"]=1000*np.sqrt(c2.mean())
        row["pooled_cosine"]=dot.sum()/np.sqrt(e2.sum()*c2.sum()) if c2.sum()>0 else 0.
        row["nonpositive_dot_fraction"]=np.mean(dot<=0)
        summary.append(row)
with (root/"prediction_summary.csv").open("w") as f:
    writer=csv.DictWriter(f,fieldnames=summary[0].keys())
    writer.writeheader()
    writer.writerows(summary)
    for row in summary:
        print(" ".join(f"{v:.3f}" for v in row.values()))
