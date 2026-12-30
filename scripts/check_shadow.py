"""Compare causal online updates to offline replay and check the 20 ms budget."""
import csv
from pathlib import Path
import sys
import numpy as np

root = Path(sys.argv[1])


def read(name):
    data = np.genfromtxt(root/name, delimiter=",", names=True)
    if not all(np.isfinite(data[k]).all() for k in data.dtype.names):
        raise ValueError(f"nonfinite data in {name}")
    return data


summary = []
np.testing.assert_array_equal(read("factors.csv")["factor"],[1,4,16])
for n, factor in enumerate((1,4,16),1):
    online = read(f"{n}.csv.online.csv")
    offline = read(f"{n}.offline.csv")
    timing = read(f"{n}.csv.timing.csv")
    np.testing.assert_array_equal(online["start_tick"],np.arange(510,8000,10))
    np.testing.assert_array_equal(timing["tick"],np.arange(500,8001,10))
    frozen = read(f"{n}.csv.snapshots.csv")
    np.testing.assert_array_equal(frozen["tick"],np.arange(510,8001,10))
    np.testing.assert_array_equal(frozen["updates"],np.arange(750))
    np.testing.assert_array_equal(frozen["rho"],np.r_[.1,online["rho"]])
    if np.min(frozen["freeze_us"])<=0:
        raise ValueError("invalid snapshot timing")
    rollout = read(f"{n}.csv.rollouts.csv")
    np.testing.assert_array_equal(rollout["tick"],frozen["tick"])
    calls = rollout["linearizations"]
    if np.any(rollout["final_nodes"]!=50) or np.any(calls<50) or np.any(calls%50):
        raise ValueError("incomplete SQP candidate horizon")
    if (np.any(rollout["feature_span"]<=0) or np.any(rollout["covariance_span"]<=0)
            or rollout["mean_span"][0]!=0 or not np.any(rollout["mean_span"][1:]>0)):
        raise ValueError("candidate variation or initial prior mismatch")
    if np.any(rollout["evaluation_us"]<=0) or np.any(rollout["evaluation_us"]>timing["solve_us"][1:]):
        raise ValueError("invalid candidate timing")
    rho = read(f"{n}.csv.rho.csv")
    np.testing.assert_array_equal(rho["tick"],frozen["tick"])
    persistence = rho["persistence"][:,None]
    if not np.all((persistence>0)&(persistence<1)) or np.ptp(persistence)!=0:
        raise ValueError("invalid probability persistence")
    path = np.column_stack([rho[f"rho{i}"] for i in range(51)])
    expected = .1 + (frozen["rho"][:,None]-.1)*persistence**np.arange(51)
    np.testing.assert_array_equal(path[:,0],frozen["rho"])
    np.testing.assert_allclose(path,expected,rtol=0,atol=1e-14)
    if np.any((path<0)|(path>1)) or np.any(np.diff(abs(path-.1),axis=1)>1e-15):
        raise ValueError("invalid probability forecast")
    gate = read(f"{n}.csv.eta.csv")
    np.testing.assert_array_equal(gate["tick"],np.repeat(frozen["tick"],50))
    np.testing.assert_array_equal(gate["node"],np.tile(np.arange(50),len(frozen)))
    if np.any(gate["beta"]<=0) or np.any(gate["m"]<0) or np.any(gate["r"]<0):
        raise ValueError("invalid uncertainty gate inputs")
    ratio = np.divide(gate["r"],gate["m"],out=np.ones_like(gate["m"]),where=gate["m"]>0)
    np.testing.assert_allclose(gate["eta"],np.maximum(0,1-ratio),atol=1e-14,rtol=0)
    np.testing.assert_array_equal(gate["eta"][:50],0.)
    # Exclude terminal solve and warmup. Report first actions separately.
    scored_gate = gate[(gate["tick"]>=3000)&(gate["tick"]<8000)]
    eta = scored_gate["eta"].reshape(500,50)
    diff = 0.
    for k in offline.dtype.names:
        np.testing.assert_allclose(online[k],offline[k],atol=1e-12,rtol=1e-12)
        diff = max(diff,float(abs(online[k]-offline[k]).max()))
    # tick 8000 closes the last transition but no new action reaches MuJoCo.
    # Include this final computation in deadline checks conservatively.
    combined = timing["solve_us"]+timing["policy_us"]
    combined[1:] += frozen["freeze_us"]
    combined[2:] += online["learn_us"]
    if np.any(combined > timing["control_us"]+.01):
        raise ValueError("inconsistent component timing")
    row = dict(factor=factor,max_diff=diff,misses=int(sum(timing["control_us"]>20000)))
    row["beta"]=gate["beta"][0]
    row["eta_active_fraction"]=np.mean(eta>0)
    row["eta_mean"]=eta.mean()
    row["first_eta_active_fraction"]=np.mean(eta[:,0]>0)
    row["first_eta_mean"]=eta[:,0].mean()
    row["rho_max_error"]=np.max(abs(path-expected))
    row["rho_persistence"]=float(persistence[0,0])
    row["linearizations"]=int(sum(calls))
    row["final_nodes"]=int(sum(rollout["final_nodes"]))
    row["evaluation_us_p95"]=np.percentile(rollout["evaluation_us"],95)
    row["freeze_us_p95"]=np.percentile(frozen["freeze_us"],95)
    row["freeze_us_max"]=max(frozen["freeze_us"])
    for k in ("learn_us","solve_us","policy_us","control_us"):
        samples = online[k] if k=="learn_us" else timing[k]
        if np.min(samples)<=0:
            raise ValueError("invalid timing")
        row[k+"_p95"]=np.percentile(samples,95)
        row[k+"_max"]=max(samples)
    scored = online[online["start_tick"]>=3000]
    row["gamma"]=scored["gamma"].mean()
    for key,offset in (("pos_mm",0),("angle_mrad",3)):
        for prefix in ("d","e"):
            row[prefix+"_"+key]=1000*np.sqrt(sum(np.mean(scored[f"{prefix}{j}"]**2)
                                                   for j in range(offset,offset+3)))
    summary.append(row)
    print(row)
with (root/"shadow_summary.csv").open("w") as f:
    writer=csv.DictWriter(f,fieldnames=summary[0].keys())
    writer.writeheader()
    writer.writerows(summary)
if any(row["misses"] for row in summary):
    raise SystemExit("Control computation exceeded 20 ms")
