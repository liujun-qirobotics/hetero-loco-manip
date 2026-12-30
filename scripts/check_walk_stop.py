"""Validate commands and completed 20 ms transitions before residual replay."""
from pathlib import Path
import json
import sys
import numpy as np

root = Path(sys.argv[1])
summary = {}
for extended in ('false','true'):
    for speed in (-.2,.2):
        name = f'{extended}-{speed}'
        trace = np.genfromtxt(root/f'{name}.csv',delimiter=',',names=True)
        a = np.loadtxt(root/f'{name}.csv.transitions.csv',delimiter=',',skiprows=1)
        if a.shape!=(749,500) or not np.isfinite(a).all():
            raise ValueError(name)
        t = np.arange(50,801)/50
        np.testing.assert_allclose(trace['time'],t,atol=1e-12,rtol=0)
        cmd = np.interp(t,[1,2.98,3,6,7,9.98,10,13,14,16],
                        [0,0,speed,speed,0,0,speed,speed,0,0])
        np.testing.assert_allclose(trace['vx_cmd'],cmd,atol=1e-12)
        np.testing.assert_array_equal(a[:,0],np.arange(510,8000,10))
        np.testing.assert_array_equal(a[:,1],a[:,0]+10)
        np.testing.assert_allclose(a[:,461],cmd[1:-1],atol=1e-12)
        np.testing.assert_array_equal(a[:,462:470],0)
        np.testing.assert_array_equal(a[:-1,482:494],a[1:,2:14])
        np.testing.assert_allclose(a[1:,98],.5*a[:-1,461],atol=1e-7)
        np.testing.assert_allclose(a[:,494],a[:,482]-a[:,470],atol=1e-12)
        np.testing.assert_allclose(a[:,482],trace['x'][2:],atol=1e-10)
        # Horizontal displacement projected onto the starting body heading.
        v = ((a[:,482]-a[:,2])*np.cos(a[:,5])+(a[:,483]-a[:,3])*np.sin(a[:,5]))/.02
        stats = {}
        for stage,start in [('walk',5),('stop',9),('restart',12),('final_stop',15)]:
            w = v[(a[:,0]>=500*start)&(a[:,0]<500*(start+1))]
            stats[stage] = dict(mean_mps=float(w.mean()),rms_mps=float(np.sqrt(np.mean(w*w))))
        summary[name] = stats
        print(name,[round(s['mean_mps'],5) for s in stats.values()])
(root/'walk_stop.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
