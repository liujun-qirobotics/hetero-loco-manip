"""Plot the frozen grid and the two preselected holdout traces."""
from pathlib import Path
import sys,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

root=Path(sys.argv[1])
sel=json.loads((root/'selection.json').read_text())
report=json.loads((root/'acceptance.json').read_text())
assert report['chosen']==sel['chosen']
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11})
fig,(a,b)=plt.subplots(2,1,figsize=(12,7.8),gridspec_kw={'height_ratios':[1,1.25]})
for i,(mode,label,color) in enumerate([('nominal','名义 MPC','#166399'),('mixed','异构 MPC (Σ0)','#c45222')]):
    w=sel['chosen'][mode]
    grid=sel['results'][mode]
    for j,(k,r) in enumerate(grid.items()):
        y=r['mean_mm'] if r['eligible'] else 0
        x=j+(i-.5)*.36
        a.bar(x,y,.34,color=color,alpha=1 if k==w else .55,label=label if j==0 else None)
        a.text(x,y+.5,('★ ' if k==w else '')+f'{y:.2f}' if y else '中断',ha='center',color=color)
    trace=np.genfromtxt(root/f'helix-{mode}-{w}.csv',delimiter=',',names=True)
    b.plot(trace['time'][300:],1000*trace['error'][300:],color=color,lw=1.3,label=f'{label}   w={w}')
a.set(xticks=range(len(grid)),xticklabels=grid.keys(),ylabel='两周期均误差 (mm)')
a.set_ylim(0,a.get_ylim()[1]*1.18)
a.set_title('独立 8 字轨迹选权    /    星号为各自选定权重',loc='left')
b.set_title('原始螺旋验收    /    两个计分圈的逐拍 TCP 误差',loc='left')
b.axvline(11,ls=':',color='#777777')
b.axhline(10,ls='--',color='#337451',label='10 mm 参考线')
b.set(xlim=(6,16),xticks=range(6,17),xlabel='仿真时间 (s)',ylabel='位置误差 (mm)')
for ax in (a,b):
    ax.spines[['top','right']].set_visible(False)
    ax.grid(axis='y',alpha=.16)
    ax.legend(loc='upper left',bbox_to_anchor=(1,1),frameon=False)
fig.tight_layout()
fig.savefig(root/'comparison.png',dpi=145)
