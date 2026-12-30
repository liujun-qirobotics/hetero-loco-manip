"""Eq. 32/45 audit. Future measurements are used only as offline diagnostics."""
import csv
from pathlib import Path
import sys
import numpy as np
import yaml

root=Path(sys.argv[1])
cfg=yaml.safe_load((root/'learning_scales_v1.yaml').read_text())
center=np.array(cfg['center'])
gain=np.array(cfg['gain'])

def load(name,header=1):
    a=np.loadtxt(root/name,delimiter=',',skiprows=header)
    if not np.isfinite(a).all():
        raise ValueError(name)
    return a

def save(name,rows):
    with (root/name).open('w') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)

s=load('mixed.csv.transitions.csv')
f=load('mixed.csv.forecast.csv').reshape(-1,50,10)
plan=load('mixed.csv.candidates.csv').reshape(-1,50,23)
basis=load('basis.csv',0)
theta=load('weights.csv',0)
ticks=np.arange(510,15500,10)
np.testing.assert_array_equal(ticks,s[:,0])
np.testing.assert_array_equal(ticks,theta[:,0])
np.testing.assert_array_equal(f[:,:,:2],plan[:,:,:2])
np.testing.assert_array_equal(plan[:,:,0],np.repeat(ticks[:,None],50,axis=1))
np.testing.assert_array_equal(plan[:,:,1],ticks[:,None]+10*np.arange(1,51))
np.testing.assert_allclose(plan[:,0,2:14],s[:,2:14],atol=1e-9,rtol=0)
np.testing.assert_allclose(plan[:,0,14:],s[:,461:470],atol=1e-12,rtol=0)
np.testing.assert_allclose(s[:,494:500]-load('mixed.csv.online.csv')[:,6:18:2],f[:,0,2:8],atol=1e-9)
w=theta[:,1:].reshape(-1,6,64)
# Split the RFF phase, not the nonlinear output. Slices follow Policy::tensor.
blocks={'x':(0,12),'omega':(12,42),'gravity':(42,72),'cmd_history':(72,99),
        'leg_position':(99,219),'leg_velocity':(219,339),'action':(339,459),'u':(459,468)}
obs=list(blocks)[1:-1]
def phase(b,data):
    l,r=blocks[b]
    return ((data-center[l:r])*gain[l:r])@basis[:,1+l:1+r].T

real={b:phase(b,s[:,2+l:2+r]) for b,(l,r) in blocks.items()}
real['o']=sum(real[b] for b in obs)
base_names=['original','x','o','xo','u','xu','ou','xou']
def alignment(y,p):
    return np.sum(y*p)/np.sqrt(np.sum(y*y)*np.sum(p*p))

rows=[]
shares=[]
peak=0.
for i in range(50):
    n=len(s)-i
    target=s[i:,494:500]
    np.testing.assert_array_equal(plan[:n,i,1],s[i:,1])
    x=phase('x',plan[:n,i,2:14])
    u=phase('u',plan[:n,i,14:])
    z=basis[:,0]+x+real['o'][:n]+u
    change=[real['x'][i:]-x,real['o'][i:]-real['o'][:n],real['u'][i:]-u]
    def predict(angles):
        return np.einsum('ijk,ik->ij',w[:n],np.sqrt(2/64)*np.cos(angles))
    def record(name,mu):
        def skill(sl):
            return 100*(1-np.sum((target[:,sl]-mu[:,sl])**2)/np.sum(target[:,sl]**2))
        total=skill(slice(None))
        late=ticks[:n]>=5500  # issue after two full laps
        late_skill=100*(1-np.sum((target[late]-mu[late])**2)/np.sum(target[late]**2))
        rows.append(dict(ms=20*(i+1),n=n,case=name,skill=total,late_skill=late_skill,
                         angle_alignment=alignment(target[:,3:],mu[:,3:]),
                         angle_vs_first=alignment(f[:n,0,5:8],mu[:,3:]),
                         angle_persistence=alignment(s[:n,497:500],target[:,3:]),
                         xyz=skill(slice(3)),
                         angles=skill(slice(3,None)),**{k:skill(j) for j,k in enumerate(cfg['axes'])}))
        return total
    # Audit every saved node, even when no future label exists at the tail.
    if i:
        tail=basis[:,0]+phase('x',plan[n:,i,2:14])+real['o'][n:]+phase('u',plan[n:,i,14:])
        check=np.einsum('ijk,ik->ij',w[n:],np.sqrt(2/64)*np.cos(tail))
        peak=max(peak,np.max(abs(check-f[n:,i,2:8])))
    scores=[]
    for mask,name in enumerate(base_names):
        mu=predict(z+sum(change[j] for j in range(3) if mask&(1<<j)))
        if mask==0:
            peak=max(peak,np.max(abs(mu-f[:n,i,2:8])))
        if mask==7:
            np.testing.assert_allclose(mu,predict(basis[:,0]+real['x'][i:]+real['o'][i:]+real['u'][i:]),atol=1e-12)
        scores.append(record(name,mu))
    for b in obs:
        record(b,predict(z+real[b][i:]-real[b][:n]))
    # Average marginal changes over all six orders of replacing the three blocks.
    parts={}
    for j,b in enumerate('xou'):
        bit=1<<j
        parts[b]=sum((scores[m|bit]-scores[m])*(1/3 if m in (0,7-bit) else 1/6)
                     for m in range(8) if not m&bit)
    np.testing.assert_allclose(sum(parts.values()),scores[7]-scores[0],atol=1e-9)
    shares.append(dict(ms=20*(i+1),**parts))
if peak>1e-10:
    raise ValueError(f'Forecast reconstruction mismatch {peak}')
print('Max prediction discrepancy',peak)
save('input_skill.csv',rows)
save('marginal_points.csv',shares)
for row in rows:
    if row['ms'] in (20,100,200,500,1000) and row['case'] in base_names:
        print(row['ms'],row['case'],*(round(row[k],2) for k in ('skill','xyz','angles')))
