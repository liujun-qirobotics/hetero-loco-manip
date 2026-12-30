"""Paired command variation experiments. Never score incomplete revolutions."""
import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

root = Path(sys.argv[1])
plt.rcParams.update({'font.family':'Noto Sans CJK JP', 'font.size':11})
fig,axes = plt.subplots(4,2,figsize=(14,9),sharex=True,sharey=True)
names = ['nominal','mixed1','mixed4','mixed16']
labels = ['名义 MPC','异构 1 倍','异构 4 倍','异构 16 倍']
summary = {}
with (root/'cases.csv').open() as f:
    cases = list(csv.DictReader(f))
for row in cases:
    name = row['case']
    idx = names.index(name.split('-')[0])
    status = int((root/f'{name}.status').read_text())
    log = (root/f'{name}.log').read_text().strip()
    complete = status in (0,2)
    if not complete and (status!=1 or 'out-of-range initial state' not in log):
        raise RuntimeError(name+' '+log)
    d = np.genfromtxt(root/f'{name}.csv',delimiter=',',names=True)
    suffix = 'transitions' if complete else 'partial'
    a = np.loadtxt(root/f'{name}.csv.{suffix}.csv',delimiter=',',skiprows=1)
    assert np.isfinite(a).all() and a.shape[1]==500
    np.testing.assert_array_equal(a[:,0],510+10*np.arange(len(a)))
    np.testing.assert_allclose(a[:,461:470][:,:3],np.stack([d[x][51:51+len(a)] for x in
        ('vx_cmd','vy_cmd','wz_cmd')],axis=1),rtol=6e-6,atol=1e-9)
    t = a[:,0]/500
    vel = ((a[:,482]-a[:,2])*np.cos(a[:,5])+(a[:,483]-a[:,3])*np.sin(a[:,5]))/.02
    early = t<5
    assert early.sum()==199
    u = a[early,461:464]
    du = np.diff(np.vstack(([d[x][50] for x in ('vx_cmd','vy_cmd','wz_cmd')],u)),axis=0)
    delta = abs(du[:,0])
    result = summary[name] = dict(status=status,log=log,end_s=float(a[-1,1]/500),
        mean_abs_delta=np.mean(abs(du),axis=0).tolist(),max_delta_vx=delta.max(),
        large_jump_count=int(sum(delta>.2)),mean_abs_delta_speed=np.mean(abs(np.diff(vel[early]))),
        min_arm_margin_rad=min(d['arm_margin_rad'][50:]),max_defect=max(d['horizon_defect'][50:]),
        max_violation=max(d['horizon_bound_violation'][50:]))
    if idx:
        result['early_corr_abs_vx_rho']=np.corrcoef(abs(u[:,0]),d['outlier_probability'][51:250])[0,1]
        result['high_pct_6_to_792']=100*np.mean(d['outlier_probability'][300:397]>.5)
    if complete:
        assert len(d)==800 and len(a)==749
        err=d['error'][300:]*1000
        result['circles_mm']=err.reshape(2,250).mean(axis=1).tolist()
        result['mean_mm']=err.mean()
        if idx:
            online=np.genfromtxt(root/f'{name}.csv.online.csv',delimiter=',',names=True)
            w=(a[:,1]>=3000)&(a[:,1]<=3960)
            result['mu_x_mm']=1000*(online['d0']-online['e0'])[w].mean()
            result['d_x_mm']=1000*online['d0'][w].mean()
    panel=axes[idx,int(float(row['weight'])>0)]
    panel.plot(t[early],u[:,0],color='#176499',lw=1.1,label='纵向指令')
    panel.plot(t[early],vel[early],color='#d4561e',lw=1.4,label='该拍纵向均速')
    panel.set_title(f"{labels[idx]}    |    大跳变 {result['large_jump_count']} 次",fontsize=11)
    panel.grid(alpha=.2)
    panel.set(xlim=(1,5),ylim=(-.65,.65))
    if panel is axes[idx,0]: panel.set_ylabel('m/s')
    panel.spines[['top','right']].set_visible(False)
assert len(summary)==8
for panel in axes[-1]: panel.set_xlabel('指令下发时间 (s)')
fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False)
fig.text(.275,.93,'原始代价',ha='center',weight='bold',fontsize=14)
fig.text(.76,.93,'增加相邻指令差代价 (0.005)',ha='center',weight='bold',fontsize=14)
fig.tight_layout(rect=(0,0,1,.92))
fig.savefig(root/'command_delta.png',dpi=145)
(root/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
for name,r in summary.items():
    print(name,round(r['mean_abs_delta'][0],4),r['large_jump_count'],r.get('high_pct_6_to_792'),r.get('mean_mm'))
