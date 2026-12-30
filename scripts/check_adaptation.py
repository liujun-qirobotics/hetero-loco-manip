"""Causal skill, frozen-model comparison and protection diagnostics on fresh runs."""
import csv
from pathlib import Path
import subprocess
import sys
import numpy as np
import yaml

root=Path(sys.argv[1])
sigma=np.array(yaml.safe_load((root/'learning_scales_v1.yaml').read_text())['sigma0'])
def read(path):
    return np.loadtxt(path,delimiter=',',skiprows=1)
def online(name):
    return read(root/f'{name}.csv.online.csv')
def save(name,rows):
    with (root/f'{name}.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
def skill(y,mu):
    return 100*(1-np.sum((y-mu)**2,axis=-1)/np.sum(y**2,axis=-1))

def replay(name):
    status=int((root/f'{name}.status').read_text())
    suffix='partial' if status==1 else 'transitions'
    data=root/f'{name}.csv.{suffix}.csv'
    dest=root/f'{name}.replay'
    subprocess.run(['build/hetero_sim/rho_replay',root/'learning_scales_v1.yaml',data,'1',dest,'--freeze-first-lap'],check=True)
    a=np.loadtxt(dest,delimiter=',')
    obs=online(name)
    np.testing.assert_array_equal(a[:,0],obs[:,0]+10)
    np.testing.assert_allclose(a[:,1],obs[:,1],atol=1e-12)
    np.testing.assert_allclose(a[:,3:9],obs[:,6:18:2],atol=1e-12)
    np.testing.assert_allclose(a[:,45],obs[:,2],atol=1e-12)
    return a

def horizon():
    name='mixed-helix'
    for controller in ('mixed','nominal'):
        label=controller+'-helix'
        assert int((root/f'{label}.status').read_text())==0
        assert len(online(label))==1499
    a=replay(name)
    obs=online(name)
    d=obs[:,5:17:2]
    assert len(d)==1499
    f=read(root/f'{name}.csv.forecast.csv').reshape(len(d),50,10)
    np.testing.assert_array_equal(f[:,:,0],np.repeat(obs[:,0,None],50,axis=1))
    np.testing.assert_array_equal(f[:,:,1],obs[:,0,None]+10*np.arange(1,51))
    np.testing.assert_allclose(f[:,0,2:8],d-a[:,3:9],atol=1e-9)
    np.testing.assert_allclose(f[:,0,9],np.r_[.1,obs[:-1,1]],atol=1e-12)
    # Pair final SQP predictions with future realized transitions, excluding missing tail labels.
    rng=np.random.default_rng(2026)
    rows=[]
    for i in range(50):
        y=d[i:]
        pred=f[:len(y),i,2:8]
        np.testing.assert_array_equal(f[:len(y),i,1],a[i:,0])
        energy=np.sum(y*y,axis=1)
        err=np.sum((y-pred)**2,axis=1)
        # Paired moving blocks (1 s), 1000 replicates; pointwise within-run interval.
        blocks=rng.integers(0,len(y)-49,size=(1000,(len(y)+49)//50))
        idx=(blocks[:,:,None]+np.arange(50)).reshape(1000,-1)[:,:len(y)]
        ci=np.percentile(100*(1-err[idx].sum(1)/energy[idx].sum(1)),[2.5,97.5])
        def score(sl):
            return skill(y[:,sl].ravel(),pred[:,sl].ravel())
        rows.append(dict(ms=(i+1)*20,n=len(y),nominal=0.,mixed=score(slice(None)),lo=ci[0],hi=ci[1],
            xyz=score(slice(3)),angles=score(slice(3,None)),after_lap1=skill(y[249:].ravel(),pred[249:].ravel())))
    save('skill',rows)
    print('Skill',[(r['ms'],round(r['mixed'],2)) for r in rows if r['ms'] in (20,100,200,500,1000)])
    # Freeze theta after the last transition ending at 6 s, keeping future inputs unchanged.
    cut=int(np.sum(a[:,0]<=3000))
    assert cut==249
    frozen=a[:,46:52]
    adapt=[]
    for lap in range(6):
        m=(obs[:,0]-500)//2500==lap
        dx=d[m,0]
        live=dx-a[m,3]
        fixed=d[m]-frozen[m]
        adapt.append(dict(lap=lap+1,n=int(m.sum()),rho=obs[m,1].mean(),trace_end=obs[m,4][-1],
                    live_x_mae_mm=1000*np.mean(abs(dx-live)),
                    frozen_x_mae_mm=1000*np.mean(abs(fixed[:,0])) if lap else None,
                    frozen_skill=skill(d[m].ravel(),frozen[m].ravel()) if lap else None,
                    skill_20ms=skill(d[m].ravel(),f[m,0,2:8].ravel())))
    save('adaptation',adapt)
    print('Frozen/live X MAE',1000*np.mean(abs(d[cut:,0]-frozen[cut:,0])),1000*np.mean(abs(a[cut:,3])))

    print('Frozen/live six-axis skill',skill(d[cut:].ravel(),frozen[cut:].ravel()),
          skill(d[cut:].ravel(),f[cut:,0,2:8].ravel()))

def disturbances():
    rows=[]
    for mode in ('nominal','mixed'):
        for trial in ('none','sequence','x','y','z'):
            name=mode+'-'+trial
            status=int((root/f'{name}.status').read_text())
            log=(root/f'{name}.log').read_text().strip()
            if status==1 and 'nonfoot-ground' not in log:
                raise RuntimeError(log)
            main=np.genfromtxt(root/f'{name}.csv',names=True,delimiter=',')
            assert len(main)==800 or status==1
            obs=online(name)
            t=obs[:,0]/500
            recovery=None if status==1 else list(map(float,log.split(':')[-1].split()))
            if mode=='mixed':
                a=replay(name)
                # Here A=v Sigma0 by the separable prior. Ratio of K_gamma to K_1
                # for the same pre-update covariance (not a retrained controller).
                cov=a[:,9:45].reshape(-1,6,6)
                v=cov[:,0,0]/sigma[0,0]
                np.testing.assert_allclose(cov,v[:,None,None]*sigma,rtol=1e-8,atol=1e-16)
                ratio=obs[:,2]*(1+v)/(1+obs[:,2]*v)
            for axis,b in zip('xyz',(4,8,12)):
                active=trial in (axis,'sequence')
                expected=100*((main['time']>=b)&(main['time']<b+.5)&active)
                np.testing.assert_array_equal(main['f'+axis],expected)
                if not active and trial!='none': continue
                if t[-1]<b: continue
                row=dict(mode=mode,trial=trial,axis=axis,status=status,
                         stop=log.splitlines()[0] if status==1 else '',
                         window_complete=bool(t[-1]>=b+3.98),
                         recovery_s=recovery['xyz'.index(axis)] if recovery and active else None,
                         last_s=main['time'][-1])
                for label,l,h in [('pre',b-1,b),('force',b,b+.5),('late',b+3,b+4)]:
                    m=(t>=l)&(t<h)
                    sel=(main['time']>=l)&(main['time']<h)
                    if m.sum()!=round((h-l)*50): continue
                    row[label+'_tcp_mm']=1000*main['error'][sel].mean()
                    if mode=='mixed':
                        row[label+'_rho']=obs[m,1].mean()
                        row[label+'_gain_ratio']=ratio[m].mean()
                        row[label+'_innovation_mm']=1000*np.linalg.norm(obs[m,6:12:2],axis=1).mean()
                if active:
                    control=np.genfromtxt(root/f'{mode}-none.csv',names=True,delimiter=',')
                    prefix=200 if trial=="sequence" else int(50*b)
                    np.testing.assert_array_equal(main["error"][:prefix],control["error"][:prefix])
                    row['peak_mm']=1000*main['error'][(main['time']>=b)&(main['time']<b+4)].max()
                rows.append(row)
    save('recovery',rows)
    for r in rows:
        print(r['mode'],r['trial'],r['axis'],r['recovery_s'],*[round(r.get(k,-1),3) for k in ('pre_tcp_mm','late_tcp_mm','pre_rho','force_rho','late_rho','force_gain_ratio')])

horizon()
disturbances()
