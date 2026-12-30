"""Select on the advancing figure eight and score the original helix separately."""
import json
from pathlib import Path
import sys
import numpy as np

root,stage=Path(sys.argv[1]),sys.argv[2]
modes=('nominal','mixed')
grid=['0.001','0.0025','0.005','0.01','0.02']
if stage not in ('select','helix'):
    raise ValueError(stage)

def score(mode,w):
    stem=f'{stage}-{mode}-{w}'
    status=int((root/(stem+'.status')).read_text())
    log=(root/(stem+'.log')).read_text().strip()
    if status==1 and any(s in log for s in ('out-of-range','Unstable base','Robot contacted','Infeasible SQP')):
        return dict(eligible=False,reason=log)
    if status not in (0,2):
        raise RuntimeError(log)
    data=np.genfromtxt(root/(stem+'.csv'),delimiter=',',names=True)
    np.testing.assert_allclose(data['time'],np.arange(800)/50,atol=1e-9)
    def xyz(key):
        return np.column_stack([data[key+'_'+axis][50:] for axis in 'xyz'])
    ref=xyz('ref')
    t=np.arange(750)/50
    phase=t*(2*np.pi/5)
    if stage=='select':
        delta=np.column_stack([-.18*t,.12*np.sin(phase),-.065*np.sin(2*phase)])
    else:
        delta=np.column_stack([-.2*t,.15*np.sin(phase),.15*(np.cos(phase)-1)])
    np.testing.assert_allclose(ref-ref[0],delta,atol=1.1e-5,rtol=0)
    np.testing.assert_allclose(np.linalg.norm(xyz('tcp')-ref,axis=1),data['error'][50:],atol=2e-5)
    err=data['error'][300:]*1000
    means=err.reshape(2,250).mean(axis=1)
    bound=float(np.max(data['horizon_bound_violation'][50:]))
    return dict(eligible=bool(bound<=1e-5),mean_mm=err.mean(),circles_mm=means.tolist(),
                p95_mm=np.sort(err)[474],max_mm=max(err),max_bound=bound,
                max_defect=max(data['horizon_defect'][50:]),min_arm_margin=min(data['arm_margin_rad'][50:]),
                mean_delta_vx=np.mean(abs(np.diff(data['vx_cmd'][50:]))),complete=True)

if stage=='select':
    selection={m:{w:score(m,w) for w in grid} for m in modes}
    chosen={}
    for m in modes:
        valid=[w for w in grid if selection[m][w]['eligible']]
        if not valid:
            raise RuntimeError('No complete feasible run for '+m)
        chosen[m]=min(valid,key=lambda w:(selection[m][w]['mean_mm'],float(w)))
    (root/'selection.json').write_text(json.dumps(dict(chosen=chosen,results=selection),indent=2,allow_nan=False)+'\n')
    print('Frozen weights',chosen)
else:
    selected=json.loads((root/'selection.json').read_text())
    chosen=selected['chosen']
    scores={m:{w:score(m,w) for w in sorted(set(chosen.values()))} for m in modes}
    report=dict(chosen=chosen,primary={m:scores[m][chosen[m]] for m in modes},matched=scores)
    for mode,grid_scores in scores.items():
        for w,result in grid_scores.items():
            if not result['eligible']:
                continue
            trace=np.genfromtxt(root/f'helix-{mode}-{w}.csv',delimiter=',',names=True)[300:]
            result['axis_mae_mm']={x:(1000*abs(trace['tcp_'+x]-trace['ref_'+x])).reshape(2,250).mean(axis=1).tolist() for x in 'xyz'}
            if mode=='mixed':
                result['rho_high_percent']=(100*(trace['outlier_probability']>.5).reshape(2,250).mean(axis=1)).tolist()
    (root/'acceptance.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(report['primary'])
