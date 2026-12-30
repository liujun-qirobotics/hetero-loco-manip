"""Offline only: fixed recorded SQP candidates, causal fitting, no future observations."""
import csv
import itertools
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import yaml

src,out,stage=Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3]
if stage not in ('select','validate'):
    raise ValueError(stage)
select=stage=='select'
n=749 if select else 1499
start=0 if select else 749
config=yaml.safe_load((src/'learning_scales_v1.yaml').read_text())
center=np.asarray(config['center'])
gain=np.asarray(config['gain'])
basis=np.loadtxt(src/'basis.csv',delimiter=',')
groups=dict(state=(0,12),angular=(12,42),gravity=(42,72),history=(72,99),
            leg_q=(99,219),leg_dq=(219,339),action=(339,459),command=(459,468))

def read(key,count):
    a=np.loadtxt(src/f'mixed.csv.{key}.csv',delimiter=',',skiprows=1,max_rows=count)
    if len(a)!=count or not np.isfinite(a).all():
        raise ValueError(key)
    return a

s=read('transitions',n)
p=read('candidates',50*n).reshape(n,50,23)
f=read('forecast',50*n).reshape(n,50,10)
ticks=510+10*np.arange(n)
np.testing.assert_array_equal(s[:,0],ticks)
np.testing.assert_array_equal(s[:,1],ticks+10)
np.testing.assert_array_equal(p[:,:,:2],f[:,:,:2])
np.testing.assert_array_equal(p[:,:,0],np.repeat(ticks[:,None],50,axis=1))
np.testing.assert_array_equal(p[:,:,1],ticks[:,None]+10*np.arange(1,51))
np.testing.assert_allclose(p[:,0,2:14],s[:,2:14],atol=1e-9,rtol=0)
np.testing.assert_allclose(p[:,0,14:],s[:,461:470],atol=1e-11,rtol=0)
# The same observation at the issue tick is used across all 50 nodes.
phase={}
for b,(l,r) in groups.items():
    data=p[:,:,2:14] if b=='state' else p[:,:,14:] if b=='command' else s[:,None,2+l:2+r]
    phase[b]=((data-center[l:r])*gain[l:r])@basis[:,1+l:1+r].T

def scales(profile):
    g=gain.copy()
    for b,(l,r) in groups.items():
        g[l:r]*=profile.get(b,1.)
    return dict(config,gain=g.tolist())

def run(item):
    name,profile=item
    cfg=scales(profile)
    with tempfile.TemporaryDirectory(dir=out) as temp:
        d=Path(temp)
        (d/'learning_scales_v1.yaml').write_text(yaml.safe_dump(cfg))
        (d/'mixed.csv.transitions.csv').symlink_to((src/'mixed.csv.transitions.csv').resolve())
        subprocess.run(['build/hetero_sim/prediction_inputs',d,str(ticks[-1]+10)],check=True)
        np.testing.assert_array_equal(np.loadtxt(d/'basis.csv',delimiter=','),basis)
        theta=np.loadtxt(d/'weights.csv',delimiter=',')
        np.testing.assert_array_equal(theta[:,0],ticks)
        w=theta[:,1:].reshape(n,6,64)
        if not select:
            (out/f'{name}.yaml').write_text(yaml.safe_dump(cfg))
            subprocess.run(['build/hetero_sim/rho_replay',d/'learning_scales_v1.yaml',
                            d/'mixed.csv.transitions.csv','1',d/'check.csv','--gamma'],check=True)
            check=np.loadtxt(d/'check.csv',delimiter=',')
    angles=basis[:,0]+phase['state']*profile.get('state',1.)
    for b in list(groups)[1:]:
        angles+=phase[b]*profile.get(b,1.)
    mu=np.einsum('nhk,njk->nhj',np.cos(angles)*np.sqrt(2/64),w)
    if name=='baseline':
        np.testing.assert_allclose(mu,f[:,:,2:8],rtol=0,atol=1e-10)
    if not select:
        np.testing.assert_allclose(mu[:,0],s[:,494:500]-check[:,3:9],rtol=0,atol=1e-10)
    if not select:
        laps=[]
        for lap in (4,5,6):
            lo=start+(lap-4)*250
            hi=lo+250
            scores=[]
            for i in range(50):
                labels=s[lo+i:hi,494:500]
                errors=labels-mu[lo:hi-i,i]
                scores.append(100*(1-np.sum(errors**2)/np.sum(labels**2)))
            laps.append(dict(lap=lap,one=scores[0],multi=np.mean(scores[1:]),last=scores[-1],
                             high_pct=100*np.mean(check[lo:hi,1]>.5)))
        save(name+'_laps',laps)
    rows=[]
    for i in range(50):
        y=s[start+i:,494:500]
        pred=mu[start:n-i,i]
        np.testing.assert_array_equal(p[start:n-i,i,1],s[start+i:,1])
        def score(cols):
            return 100*(1-np.sum((y[:,cols]-pred[:,cols])**2)/np.sum(y[:,cols]**2))
        rows.append(dict(name=name,ms=20*(i+1),n=len(y),skill=score(slice(None)),
                         xyz=score(slice(3)),angles=score(slice(3,None))))
    v=np.array([r['skill'] for r in rows])
    metrics=dict(name=name,one=v[0],multi=v[1:].mean(),last=v[-1],
                 positive=int(sum(v>0)),worst=min(v),**{b:profile.get(b,1.) for b in groups})
    if not select:
        metrics.update(high_pct=100*np.mean(check[start:,1]>.5),rho=check[start:,1].mean())
    return metrics,rows

def save(key,rows):
    with (out/f'{stage}_{key}.csv').open('w') as file:
        writer=csv.DictWriter(file,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)

if select:
    configs={'baseline':{}}
    def add(name,profile):
        profile={k:v for k,v in profile.items() if v!=1}
        if profile not in configs.values():
            configs[name]=profile
    for b in groups:
        for v in (.25,.5,2.):
            add(f'{b}_{v}',{b:v})
    for v in (.125,.25,.5,.75):
        add(f'obs_{v}',dict.fromkeys(list(groups)[1:-1],v))
    for motion,leg,action,cmd in itertools.product((.5,1.),(.25,.5,1.),(.125,.5,1.),(1.,2.)):
        add(f'group_{motion}_{leg}_{action}_{cmd}',dict(angular=motion,leg_q=leg,leg_dq=leg,action=action,command=cmd))
else:
    configs=json.loads((out/'selection.json').read_text())['profiles']
with ThreadPoolExecutor(max_workers=4) as pool:
    outputs=list(pool.map(run,configs.items()))
metrics=[m for m,_ in outputs]
save('scores',metrics)
save('horizons',[r for _,rows in outputs for r in rows])
if select:
    # Eligibility uses the first three laps only. Reference is always eligible.
    eligible=[m for m in metrics if m['one']>=metrics[0]['one']]
    selected=max(eligible,key=lambda m:m['multi'])['name']
    free=max(metrics,key=lambda m:m['multi'])['name']
    report=dict(n=len(metrics),eligible=len(eligible),selected=selected,unconstrained=free,
                profiles={b:configs[b] for b in dict.fromkeys(['baseline',selected,free])})
    (out/'selection.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report)
else:
    for m in metrics:
        print(m)
