"""Summarize complete runs and retain stop diagnostics for censored trials."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
import yaml

root = Path(sys.argv[1])
config = yaml.safe_load((root/'mixed.yaml').read_text())['phase_one']['ros__parameters']
summary = {}
with (root/'cases.csv').open() as f:
    cases = list(csv.DictReader(f))
for case in cases:
    name = case['case']
    status = int((root/f'{name}.status').read_text())
    log = (root/f'{name}.log').read_text().strip()
    path = root/f'{name}.csv'
    out = summary[name] = dict(status=status, log=log)
    if not path.exists() or not path.stat().st_size:
        raise RuntimeError(f'Missing telemetry for {name}')
    d = np.genfromtxt(path, names=True, delimiter=',')
    active = d[d['time'] >= 1]
    out.update(last_s=d['time'][-1], max_bound=max(active['horizon_bound_violation']),
               max_defect=max(active['horizon_defect']), min_margin=min(active['arm_margin_rad']))
    if case['mode']=='mixed':
        out['rho_high_fraction'] = np.mean(active['outlier_probability']>.5)
    if status == 1:
        prefix = root/'diag' if (root/'diag'/path.name).exists() else root
        out['stop'] = (prefix/f'{name}.log').read_text().strip()
        if 'out-of-range' in log:
            a = np.genfromtxt(prefix/(path.name+'.arm.csv'), names=True, delimiter=',')
            j = a[a['joint']==2]
            prev, last = j[-2:]
            out.update(stop_s=round(last['time'],3), q=last['q'], prev_q=prev['q'],
                       prev_dq=prev['dq'], cmd=last['previous_command'],
                       predicted_q=prev['q']+.02*last['previous_command'],
                       rho_at_command=prev['rho'])
    elif status in (0,2):
        assert len(d)==800
        rho = np.loadtxt(str(path)+'.rho.csv', delimiter=',', skiprows=1)
        online = np.loadtxt(str(path)+'.online.csv', delimiter=',', skiprows=1)
        np.testing.assert_array_equal(rho[:,0], np.arange(510,8001,10))
        np.testing.assert_allclose(rho[:,2],np.r_[.1,online[:,1]],atol=1e-12,rtol=0)
        forecast = .1+(rho[:,2:3]-.1)*config['rho_persistence']**np.arange(51)
        np.testing.assert_allclose(rho[:,2:],forecast,atol=1e-12,rtol=0)
        q = np.loadtxt(str(path)+'.transitions.csv',delimiter=',',skiprows=1,usecols=range(8,14))
        out['mean_pose_distance_rad']=np.linalg.norm(q-config['safe_arm_pose'],axis=1).mean()
        err = d['error']*1000
        if name.startswith('helix'):
            out['means_mm'] = err[300:].reshape(2,250).mean(axis=1).tolist()
            out['overall_mm'] = err[300:].mean()
        else:
            out['post_force_mm'] = [err[i:i+175].mean() for i in (225,425,625)]
    else:
        raise RuntimeError(log)
    print(name,out)
(root/'mixed_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
