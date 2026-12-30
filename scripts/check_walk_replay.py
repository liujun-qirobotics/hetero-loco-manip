"""3E-6d-2. Replay diagnostics only, with no feedback into the recorded commands."""
import csv
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

src, out = map(Path, sys.argv[1:])
sigma = np.array(yaml.safe_load((out/'learning_scales_v1.yaml').read_text())['sigma0'])
plt.rcParams.update({'font.family':['Noto Sans CJK JP'], 'font.size':11})
windows = dict(idle=(2,3), walk=(3,6), brake=(6,7), stop=(7,10), settled=(9,10),
               restart=(10,13), brake2=(13,14), stop2=(14,16), settled2=(15,16))
rows = []
colors = ['#c04431','#1666ad','#00866e']
factors = (1,4,16)

def avg(x):
    return np.convolve(x,np.ones(10)/10,'valid')

def odds(e,a,k):
    def ll(mult):
        s = a+mult*k*sigma
        w = np.linalg.solve(np.linalg.cholesky(s),e[:,:,None])
        return -.5*(np.linalg.slogdet(s)[1]+(w*w).sum(axis=(1,2)))
    return ll(12)-ll(1)-np.log(9)

def run(extended,speed):
    name = f'{extended}-{speed}'
    data = np.loadtxt(src/f'{name}.csv.transitions.csv',delimiter=',',skiprows=1)
    assert data.shape==(749,500) and np.isfinite(data).all()
    tick = data[:,1]
    np.testing.assert_array_equal(tick,np.arange(520,8001,10))
    t = tick/500
    d = data[:,494]*1000
    np.testing.assert_allclose(d,1000*(data[:,482]-data[:,470]),atol=1e-10)
    vx = (data[:,482]-data[:,2])/.02
    cmd = (data[:,470]-data[:,2])/.02
    series = [t,cmd,vx,d]
    header = ['end_s','nominal_vx_world','vx_world','dx_mm']
    fig,ax = plt.subplots(5,1,figsize=(13,10),sharex=True)
    pose = '前伸' if extended=='true' else '收拢'
    title = f'Go2 走停回放    /    Piper {pose}    /    {speed:+.1f} m/s'
    fig.suptitle(title,x=.12,y=.988,ha='left',weight='bold',fontsize=17)
    def line(i,x,c,label,raw=False):
        if raw:
            ax[i].plot(t,x,color=c,alpha=.18,lw=.65)
        ax[i].plot(t[9:],avg(x),color=c,lw=1.65,label=label)
    ax[0].plot(t,cmd,'--',color='#22283f',label='名义速度')
    line(0,vx,'#6b50a1','实际速度',True)
    line(1,d,'#20273c','实际残差',True)
    for k,c in zip(factors,colors):
        r = np.loadtxt(out/f'{name}-{k}.dat',delimiter=',')
        assert r.shape==(749,46) and np.isfinite(r).all()
        np.testing.assert_array_equal(r[:,0],tick)
        rho,gamma = r[:,1],r[:,-1]
        a = r[:,9:45].reshape(-1,6,6)
        score = odds(r[:,3:9],a,k)
        np.testing.assert_allclose(score,r[:,2],atol=1e-9)
        np.testing.assert_allclose(rho,np.exp(-np.logaddexp(0,-score)),atol=1e-12)
        np.testing.assert_allclose(gamma,np.exp(-np.logaddexp(0,score)),atol=1e-12)
        e = r[:,3]*1000
        mu = d-e
        series.extend([mu,e,rho,gamma])
        header.extend(f'{s}_{k}' for s in ('mu_mm','e_mm','rho','gamma'))
        for i,z in enumerate([mu,abs(e),rho,gamma],1):
            line(i,z,c,f'{k}Σ0',i>=3)
        for phase,(start,end) in windows.items():
            idx = (t>start)&(t<=end)
            assert idx.sum()==50*(end-start)
            err = abs(e[idx])
            hits = np.flatnonzero((avg(err)<=.5)&(avg(rho[idx])<=.5))
            recovery = round((hits[0]+10)*.02,2) if hits.size else None
            rows.append(dict(arm=pose,v=speed,k=k,phase=phase,d_mm=d[idx].mean(),
                mu_mm=mu[idx].mean(),mae_mm=err.mean(),nominal_mae_mm=abs(d[idx]).mean(),
                high_pct=100*np.mean(rho[idx]>.5),gamma=gamma[idx].mean(),
                low_gamma_pct=100*np.mean(gamma[idx]<.01),
                recovery_s=recovery if phase in ('stop','stop2') else None))
    np.savetxt(out/f'{name}.csv',np.column_stack(series),delimiter=',',comments='',header=','.join(header))
    for i,(a,label) in enumerate(zip(ax,['世界 X 速度\n(m/s)','X 残差与预测\n(mm/拍)','绝对创新量\n(mm/拍)','异常概率 ρ','学习权重 γ'])):
        a.set_ylabel(label)
        for l,h in [(6,7),(13,14)]: a.axvspan(l,h,color='#f6dfba',alpha=.55,zorder=-2)
        for l,h in [(7,10),(14,16)]: a.axvspan(l,h,color='#d8e8fa',alpha=.55,zorder=-2)
        a.grid(axis='y',alpha=.22)
        a.spines[['top','right']].set_visible(False)
        a.legend(loc='center left',bbox_to_anchor=(1,0.5),frameon=False)
        if i>=3: a.set_ylim(-.05,1.05)
    for x,s in [(2,'静止'),(4.5,'定速'),(6.5,'减速'),(8.5,'停止'),(11.5,'重启'),(13.5,'减速'),(15,'停止')]:
        ax[0].text(x,1.06,s,transform=ax[0].get_xaxis_transform(),ha='center')
    ax[-1].set(xticks=range(1,17),xlim=(1,16),xlabel='仿真时间 (s)')
    fig.text(.12,.015,'曲线为过去 0.20 s 的均值，虚线为名义速度，浅色细线为逐拍值。每拍 20 ms。')
    fig.subplots_adjust(top=.90,bottom=.09,left=.12,right=.86,hspace=.18)
    fig.savefig(out/f'{name}.png',dpi=140)
    plt.close(fig)

for arm in ('false','true'):
    for v in (-.2,.2):
        run(arm,v)
with (out/'summary.csv').open('w') as f:
    writer = csv.DictWriter(f,fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)
