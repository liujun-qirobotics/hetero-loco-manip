"""Score 6 continuous laps. No learner reset, no mixing metres with radians."""
import csv
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

root=Path(sys.argv[1])
weights=json.loads((root/'selection.json').read_text())['chosen']
fig,axes=plt.subplots(5,1,figsize=(13,10),sharex=True)
rows=[]
def norm(a):
    return 1000*np.linalg.norm(a,axis=1)

for mode,color in [('nominal','#216398'),('mixed','#c54e22')]:
    assert int((root/f'{mode}.status').read_text()) in (0,2)
    def read(suffix):
        return np.loadtxt(root/f'{mode}.csv.{suffix}.csv',delimiter=',',skiprows=1)
    main=np.genfromtxt(root/f'{mode}.csv',names=True,delimiter=',')
    np.testing.assert_allclose(main['time'],np.arange(1550)/50,atol=1e-9)
    a=read('transitions')
    gp=np.loadtxt(root/f'{mode}.dat',delimiter=',')
    assert a.shape==(1499,500) and gp.shape==(1499,46)
    assert np.isfinite(a).all() and np.isfinite(gp).all()
    np.testing.assert_array_equal(a[:,0],np.arange(510,15500,10))
    np.testing.assert_array_equal(a[:,1],gp[:,0])
    np.testing.assert_array_equal(a[:-1,482:494],a[1:,2:14])
    np.testing.assert_allclose(a[:,494:497],a[:,482:485]-a[:,470:473],atol=1e-12)
    t=(main['time'][50:]-1)
    phase=2*np.pi*t/5
    ref=np.column_stack([main['ref_'+j][50:] for j in 'xyz'])
    np.testing.assert_allclose(ref-ref[0],np.column_stack([-.2*t,.15*np.sin(phase),.15*(np.cos(phase)-1)]),atol=1.1e-5,rtol=0)
    tcp=main['error'][50:]*1000
    rho=gp[:,1]
    e=gp[:,3:9]
    d=a[:,494:500]
    applied=d.copy()
    if mode=='mixed':
        online=read('online')
        np.testing.assert_allclose(online[:,1],rho,atol=1e-12)
        np.testing.assert_allclose(online[:,6:18:2],e,atol=1e-12)
        eta=read('eta')[::50][:-1]
        snap=read('snapshots')[:-1]
        np.testing.assert_array_equal(eta[:,0],a[:,0])
        np.testing.assert_array_equal(snap[:,0],a[:,0])
        np.testing.assert_allclose(snap[:,2],np.r_[.1,rho[:-1]],atol=1e-12)
        # Actual prediction uses the prior snapshot; posterior rho above is for scoring.
        r=snap[:,2,None]
        pred=(1-r)*(a[:,470:476]+eta[:,5,None]*(d-e))+r*a[:,2:8]
        applied=a[:,482:488]-pred
        applied[:,3:]=np.arctan2(np.sin(applied[:,3:]),np.cos(applied[:,3:]))
    metrics=dict(rho=rho,high_pct=(rho>.5)*100.,innovation_mm=norm(e[:,:3]),
                 innovation_mrad=norm(e[:,3:]),model_mm=norm(applied[:,:3]),
                 model_mrad=norm(applied[:,3:]),raw_mm=norm(d[:,:3]))
    np.savetxt(root/f'{mode}_series.csv',np.column_stack([t[1:],tcp[1:],*metrics.values()]),
               delimiter=',',header='start_s,tcp_mm,'+','.join(metrics),comments='')
    for i in range(6):
        sl=slice(i*250,(i+1)*250)
        mask=(a[:,0]-500)//2500==i
        assert mask.sum()==250-(i==0)
        row=dict(mode=mode,weight=weights[mode],lap=i+1,n=int(mask.sum()),tcp_mm=tcp[sl].mean(),
                 p95_mm=np.sort(tcp[sl])[237],max_mm=tcp[sl].max(),
                 **{key:values[mask].mean() for key,values in metrics.items()})
        rows.append(row)
        print(mode,i+1,*[round(float(x),3) for x in list(row.values())[4:]])
    label=mode+' w='+weights[mode]
    for ax,series in zip(axes,[tcp,rho,metrics['innovation_mm'],metrics['innovation_mrad'],metrics['model_mm']]):
        times=t if len(series)==1500 else t[1:]
        ax.plot(times,series,color=color,alpha=.14,lw=.5)
        ax.plot(times[9:],np.convolve(series,np.ones(10)/10,'valid'),color=color,label=label,lw=1.2)
with (root/'laps.csv').open('w') as f:
    writer=csv.DictWriter(f,fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)
for ax,text in zip(axes,['TCP (mm)','Posterior rho','GP error (mm)','GP error (mrad)','MPC error (mm)']):
    ax.set_ylabel(text)
    ax.grid(alpha=.25)
    ax.spines[['top','right']].set_visible(False)
axes[0].axhline(10,ls='--',color='#367948',lw=1)
axes[0].legend(ncol=2,frameon=False)
axes[-1].set(xlim=(0,30),xticks=np.arange(0,31,5),xlabel='Trajectory time (s), transitions aligned to command start')
fig.suptitle('Six continuous laps | 0.2 s trailing means over raw samples | nominal GP and rho are offline')
fig.tight_layout()
fig.savefig(root/'series.png',dpi=150)
