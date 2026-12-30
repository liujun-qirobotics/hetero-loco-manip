"""Joint likelihood diagnostics. All counterfactuals keep the recorded motion fixed."""
import json
from pathlib import Path
import sys
import numpy as np
import yaml

root = Path(sys.argv[1])
sigma = np.array(yaml.safe_load((root/'learning_scales_v1.yaml').read_text())['sigma0'])
axes = ['x','y','z','yaw','pitch','roll']
factors = [1,4,16]
runs = dict(nominal=4,mixed1=1,mixed4=4,mixed16=16)
summary = {}

def score(e, a, k, keep=slice(None)):
    def ll(mult):
        s = (a + mult*k*sigma)[:,keep,:][:,:,keep]
        w = np.linalg.solve(np.linalg.cholesky(s), e[:,keep,None])
        nis = (w*w).sum(axis=(1,2))
        return -.5*(np.linalg.slogdet(s)[1]+nis),nis
    ref,nis = ll(1)
    wide,_ = ll(12)
    return wide-ref-np.log(9),nis

def high(x):
    return round(100*np.mean(x>0),2)

for name,live in runs.items():
    main = np.genfromtxt(root/f'{name}.csv',delimiter=',',names=True)
    suffix = 'partial' if (root/f'{name}.csv.partial.csv').exists() else 'transitions'
    transitions = np.loadtxt(root/f'{name}.csv.{suffix}.csv',delimiter=',',skiprows=1)
    for k in factors:
        tag = f'{name}-{k}'
        data = np.loadtxt(root/f'{tag}.dat',delimiter=',')
        assert np.isfinite(data).all()
        tick = data[:,0].astype(int)
        np.testing.assert_array_equal(tick,520+10*np.arange(len(data)))
        e = data[:,3:9]
        a = data[:,9:].reshape(-1,6,6)
        odds,nis = score(e,a,k)
        np.testing.assert_allclose(odds,data[:,2],atol=1e-9,rtol=1e-10)
        np.testing.assert_allclose(np.exp(-np.logaddexp(0,-odds)),data[:,1],atol=1e-12)
        if live==k:
            if name=='nominal':
                obs = np.genfromtxt(root/'nominal.csv.online.csv',delimiter=',',names=True)
                np.testing.assert_allclose(obs['rho'],data[:,1],atol=1e-12)
            else:
                arm = np.genfromtxt(root/f'{name}.csv.arm.csv',delimiter=',',names=True)
                np.testing.assert_allclose(arm['rho'][arm['joint']==2][1:],data[:,1],atol=1e-11)
                i = tick//10 < len(main)
                np.testing.assert_allclose(main["outlier_probability"][tick[i]//10],data[i,1],atol=6e-7)
        win = (tick>=3000)&(tick<=3960)
        assert win.sum()==97
        dropped = [high(score(e[win],a[win],k,np.arange(6)!=j)[0]) for j in range(6)]
        fixed = [high(score(e[win],a[win],f)[0]) for f in factors]
        std = np.sqrt(np.diagonal(a[win]+k*sigma,axis1=1,axis2=2))
        rms = np.sqrt(np.mean((e[win]/std)**2,axis=0)).round(2).tolist()
        # Keep covariance, all other axes and posterior history fixed.
        np.testing.assert_array_equal(tick,transitions[:,1])
        dx = transitions[:,-6]
        np.testing.assert_allclose(dx,transitions[:,482]-transitions[:,470],atol=1e-12)
        no_x_mean = e.copy()
        no_x_mean[:,0] = dx
        without = score(no_x_mean,a,k)[0]
        stats = {}
        for label,values in [('residual',dx),('predicted',dx-e[:,0]),('innovation',e[:,0])]:
            mm = values[win]*1000
            stats[label] = dict(mean_mm=mm.mean(),rms_mm=np.sqrt(np.mean(mm**2)))
        summary[tag] = dict(x=stats,no_x_mean_high=high(without[win]),
            early_no_x_mean_high=high(without[tick<3000]),samples=len(data),all_high=high(odds),early_high=high(odds[tick<3000]),
            window_high=high(odds[win]),median_nis=round(np.median(nis[win]),2),
            standardized_rms=dict(zip(axes,rms)),drop_high=dict(zip(axes,dropped)),
            frozen_high=dict(zip(factors,fixed)),mean_gamma=float(np.mean(1-data[win,1])))
        print(tag,summary[tag])
(root/'rho_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
