"""3B-3: fit on flat steps only. Home data are read after calibration."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
import yaml

root = Path(sys.argv[1])
width = .25
axes = ["x","y","z","yaw","pitch","roll"]


def load(name, end):
    path = root / (name + ".csv.transitions.csv")
    expected = ["start_tick","end_tick"] + [f"{key}{i}" for key,n in
        [("x",12),("o",447),("u",9),("nominal",12),("next",12),("d",6)] for i in range(n)]
    with path.open() as f:
        if next(csv.reader(f)) != expected:
            raise ValueError(f"{name}: unexpected layout")
    a = np.loadtxt(path, delimiter=",", skiprows=1)
    ticks = np.arange(510,end,10)
    if a.shape != (len(ticks),500) or not np.isfinite(a).all():
        raise ValueError(f"{name}: invalid sample count or data")
    np.testing.assert_array_equal(a[:,0],ticks)
    np.testing.assert_array_equal(a[:,1],ticks+10)
    np.testing.assert_array_equal(a[1:,2:14],a[:-1,482:494])
    diff = a[:,482:488]-a[:,470:476]
    diff[:,3:] = np.arctan2(np.sin(diff[:,3:]),np.cos(diff[:,3:]))
    np.testing.assert_allclose(diff,a[:,-6:],atol=1e-12,rtol=0)
    return a


def fit():
    trials = []
    for extended in ("true","false"):
        for axis in range(3):
            for sign in (-1,1):
                amp = sign*(.4 if axis==2 else .2)
                a = load(f"step-{extended}-{axis}-{amp}",4500)
                active = a[(a[:,0]>=1500)&(a[:,0]<3500)]
                u = np.zeros(9)
                u[axis] = amp
                np.testing.assert_array_equal(active[:,461:470],np.tile(u,(200,1)))
                trials.append(active)
    # Pool within-trial variation; do not label between-command bias as noise.
    steady = np.stack([a[100:,-6:] for a in trials])
    centered = (steady-steady.mean(axis=1,keepdims=True)).reshape(-1,6)
    cov = centered.T@centered/(12*99)
    sigma = .9*cov + .1*np.diag(np.diag(cov))
    np.linalg.cholesky(sigma)
    inputs = np.vstack(trials)[:,2:470]
    # Physical scale floors, including unexcited arm rates. Observations are
    # already scaled by deploy.yaml. Equalize x, o and u as three blocks.
    floor = np.array([1,1,.05,.5,.15,.15]+[.5]*6+[.1]*447+[.6,.4,.6]+[1.5]*6)
    block = np.repeat([12,447,9],[12,447,9])
    center = inputs.mean(axis=0)
    scale = np.maximum(inputs.std(axis=0),floor)
    gain = width/(scale*np.sqrt(3*block))
    config = dict(version=1,dt_s=.02,axes=axes,kernel_width=width,
                  center=center.tolist(),gain=gain.tolist(),sigma0=sigma.tolist())
    (root/"learning_scales.yaml").write_text(yaml.safe_dump(config,sort_keys=False))
    return trials, sigma, gain


def describe(groups, gain):
    d = np.vstack(groups)[:,-6:]*1000
    summary = {"samples":len(d),"mean":d.mean(0).tolist(),
               "rms":np.sqrt((d*d).mean(0)).tolist(),
               "abs_p95":np.percentile(abs(d),95,axis=0).tolist()}
    for lag in (1,50):
        delta = np.vstack([a[lag:,2:470]-a[:-lag,2:470] for a in groups])
        for name,g in (("raw",1.),("scaled",gain)):
            k = np.exp(-.5*np.sum((delta*g/width)**2,axis=1))
            summary[f"{name}_{lag}_kernel_p05_p50_p95"] = np.percentile(k,[5,50,95]).tolist()
    return summary


trials, sigma, gain = fit()
home = load("home",8000)
summary = {"axes":axes,"units":"mm, mrad per 20 ms",
           "sigma0_std":(1000*np.sqrt(sigma.diagonal())).tolist(),
           "steps":describe(trials,gain)}
for i,tick in enumerate((3000,5500),1):
    circle = home[(home[:,0]>=tick)&(home[:,0]<tick+2500)]
    summary[f"home_{i}"] = describe([circle],gain)
report = json.dumps(summary,indent=2,allow_nan=False)
(root/"statistics.json").write_text(report+"\n")
print(report)
