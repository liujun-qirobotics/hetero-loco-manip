"""Exact realized-update attribution and same-input kernel counterfactuals."""
from pathlib import Path
import sys,json
import numpy as np
import yaml
from scipy.spatial.distance import cdist
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

src,walk,out=map(Path,sys.argv[1:])
cfg=yaml.safe_load((out/'learning_scales_v1.yaml').read_text())
sigma=np.array(cfg['sigma0'])
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11})

def replay(kernel,y,k,fixed=None):
    # P0 = 4 K tensor Sigma0. Scalar responsibilities preserve separability.
    cov=4*kernel.copy()
    mean=np.zeros_like(y)
    gamma=np.zeros(len(y))
    white=np.linalg.cholesky(sigma)
    for j in range(len(y)):
        v=cov[j,j]
        e=y[j]-mean[j]
        nis=np.linalg.norm(np.linalg.solve(white,e))**2
        odds=-np.log(9)+3*np.log((v+k)/(v+12*k))+.5*nis*(1/(v+k)-1/(v+12*k))
        g=gamma[j]=np.exp(-np.logaddexp(0,odds)) if fixed is None else fixed[j]
        cross=cov[j+1:,j]
        weight=cross*(g/(k+g*v))
        mean[j+1:]+=weight[:,None]*e
        cov[j+1:,j+1:]-=np.outer(weight,cross)
    return mean[:,0]*1000,gamma

def analyze(name,k,path):
    s=np.loadtxt(path,delimiter=',',skiprows=1)
    a=np.loadtxt(out/f'{name}.dat',delimiter=',')
    np.testing.assert_array_equal(s[:,1],a[:,0])
    if name!='walk':
        np.testing.assert_allclose(a[:,:45],np.loadtxt(src/f'{name}-{k}.dat',delimiter=','),atol=1e-13,rtol=0)
    t=a[:,0]/500
    w=(t>=6)&(t<=7.92) if name!='walk' else (t>=8)&(t<=9.92)
    assert w.sum()==97
    phi,delta=a[:,46:110],a[:,110:]
    gamma=a[:,45]
    y=s[:,494:500]
    d=1000*y[:,0]
    mu=d-1000*a[:,3]
    # Rows are queries. Exclude the current and all future updates.
    contrib=np.tril(phi@delta.T,-1)*1000
    np.testing.assert_allclose(contrib.sum(1),mu,atol=1e-10,rtol=0)
    c=contrib[w].mean(0)
    z=(s[:,2:470]-cfg['center'])*cfg['gain']
    dist=np.array([cdist(b,b,'sqeuclidean') for b in (z[:,:12],z[:,12:459],z[:,459:])])
    exact=np.exp(-dist.sum(0)/(2*cfg['kernel_width']**2))
    rff=phi@phi.T
    check,g=replay(rff,y,k)
    np.testing.assert_allclose(check,mu,atol=1e-8,rtol=0)
    np.testing.assert_allclose(g,gamma,atol=1e-8,rtol=0)
    alt,ga=replay(exact,y,k)
    frozen,_=replay(exact,y,k,gamma)
    history=t<t[w][0]
    near=exact[w][:,history].argmax(1)
    idx=np.flatnonzero(w)
    # Select opposite signs with a nontrivial gap; also expose same-sign mismatches.
    pairs=(exact[idx,:][:,history]>=.7)&(d[idx,None]*d[history]<0)&(abs(d[idx,None]-d[history])>=1)
    best=np.argsort(-abs(c))[:10]
    parts=dist[:,w,:][:,:,best].mean(1)@abs(c[best])
    parts/=parts.sum()
    nominal=(s[:,470]-s[:,2])*1000
    actual=(s[:,482]-s[:,2])*1000
    np.testing.assert_allclose(actual-nominal,d,atol=1e-10)
    table=np.column_stack([t,s[:,461],nominal,actual,d,mu,gamma,c,exact[w].mean(0),rff[w].mean(0),alt,ga,frozen])
    np.savetxt(out/f'{name}.csv',table,delimiter=',',comments='',
      header='end_s,vx_cmd,nominal_mm,actual_mm,d_mm,mu_mm,gamma,contribution_mm,avg_kernel,avg_rff,exact_mu_mm,exact_gamma,fixed_gamma_mu_mm')
    np.savetxt(out/f'{name}_pairs.csv',np.column_stack([t[idx],t[near],exact[idx,near],rff[idx,near],d[idx],d[near]]),
      delimiter=',',comments='',header='query_s,nearest_history_s,kernel,rff,query_d_mm,history_d_mm')
    stats=dict(window=[t[idx[0]],t[idx[-1]]],mu=mu[w].mean(),d=d[w].mean(),gamma=gamma[w].mean(),
        exact_mu=alt[w].mean(),exact_gamma=ga[w].mean(),fixed_gamma_mu=frozen[w].mean(),
        exact_mae=abs(alt[w]-d[w]).mean(),mae=abs(mu[w]-d[w]).mean(),
        kernel_rmse=np.sqrt(np.mean(((exact-rff)[w][:,history])**2)),
        opposite_pairs=int(pairs.sum()),nearest_median=np.median(exact[idx,near]),
        top10_distance_share=parts.tolist(),top10_s=t[best].tolist(),
        contributions={str(j):c[(t>=j)&(t<j+1)].sum() for j in range(1,int(t[w][-1])+1)})
    stats['pair_count']=int(w.sum()*history.sum())
    stats['gains']={key:[float(min(gain)),float(max(gain))] for key,gain in
        zip(('state','obs','cmd'),np.split(cfg['gain'],[12,459]))}
    if pairs.any():
        i,j=np.unravel_index(np.where(pairs,exact[w][:,history],-1).argmax(),pairs.shape)
        q=idx[i]
        stats['opposite_example']=[t[q],t[j],exact[q,j],d[q],d[j]]
    if name=='mixed1':
        u=s[:,461]
        prev=np.r_[np.nan,u[:-1]]
        stats['groups']={}
        groups={'near_zero_after_reverse':(abs(u)<.01)&(prev<-.2),
                'other_near_zero':(abs(u)<.01)&~(prev<-.2),
                'large_reverse':u<-.2,'remaining':(abs(u)>=.01)&(u>=-.2)}
        for label,mask in groups.items():
            m=mask&(t<3)
            stats['groups'][label]=dict(n=int(m.sum()),contribution=c[m].sum(),
                gamma=gamma[m].mean(),d=d[m].mean(),actual=actual[m].mean())
        stats['from_5s']=c[t>=5].sum()
        stats['switch_sensitivity']={str(b):c[(t<3)&(abs(u)<b)&(prev<-.2)].sum() for b in (.005,.01,.02)}
        fig,ax=plt.subplots(3,1,figsize=(11,6),sharex=True)
        sel=(t>=2.2)&(t<=2.8)
        for panel,values,label in zip(ax,[[(nominal,'名义位移'),(actual,'实测位移')],[(d,'实际残差'),(mu,'预测残差')],[(gamma,'学习权重')]],['mm/拍','mm/拍','γ']):
            for (v,legend),color in zip(values,['#1864a1','#ca4e26']):
                panel.plot(t[sel],v[sel],'.-',color=color,label=legend)
            panel.legend(loc='center left',bbox_to_anchor=(1,0.5),frameon=False)
            panel.set_ylabel(label)
            panel.grid(alpha=.2)
            for x in (2.46,2.52): panel.axvline(x,color='#90651b',ls='--')
        ax[2].set_xlabel('转移结束时间 (s)')
        fig.suptitle('早期指令切换与学习权重    /    虚线标出 2.46 s 和 2.52 s')
        fig.tight_layout()
        fig.savefig(out/'switch.png',dpi=140)
        plt.close(fig)
        fig,ax=plt.subplots(3,1,figsize=(12,8),sharex=True)
        for v,color,label in [(d,'#939fa9','实际残差'),(mu,'#b03624','64 维 RFF'),(alt,'#007d73','精确高斯核')]:
            ax[0].plot(t,v,color=color,lw=1.4,label=label)
        ax[0].set_ylabel('X 残差 (mm/拍)')
        ax[1].bar(t,c,width=.019,color=np.where(c<0,'#b03624','#156695'))
        ax[1].set_ylabel('单次更新贡献 (mm)')
        ax[2].plot(t,np.cumsum(c),color='#203954',lw=2)
        ax[2].axhline(mu[w].mean(),ls='--',color='#b03624',label=f'{mu[w].mean():.3f} mm')
        ax[2].set_ylabel('累计贡献 (mm)')
        for panel in ax:
            panel.axvspan(6,7.92,color='#e3effb',zorder=-2)
            panel.grid(axis='y',alpha=.22)
            panel.spines[['top','right']].set_visible(False)
        ax[0].legend(ncol=3,loc='upper right')
        ax[2].legend(loc='upper right')
        ax[2].set(xlim=(1,8),xlabel='转移结束时间 (s)')
        fig.suptitle('螺旋轨迹  /  1 倍参考协方差     ·     蓝色区间 97 拍预测均值的历史来源')
        fig.tight_layout()
        fig.savefig(out/'history.png',dpi=150)
        plt.close(fig)
    print(name,stats)
    return stats

stats={f'mixed{k}':analyze(f'mixed{k}',k,src/f"mixed{k}.csv.{'transitions' if k==16 else 'partial'}.csv") for k in (1,4,16)}
stats['walk']=analyze('walk',1,walk/'true--0.2.csv.transitions.csv')
(out/'summary.json').write_text(json.dumps(stats,indent=2,allow_nan=False)+'\n')
