"""3E-5 integration smoke check. Tracking accuracy is reported separately."""
import csv
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

root = Path(sys.argv[1])
report = {}
commands = {}
cases=[("nominal","nominal",4),("learned","learned",4)]
if (root/"cases.csv").exists():
    with (root/"cases.csv").open() as f:
        manifest=list(csv.DictReader(f))
    sweep=[cases[0]]+[(f"learned{i}","learned",i) for i in (1,4,16)]
    actual=[(r["case"],r["mode"],int(r["factor"])) for r in manifest]
    if actual not in (cases,sweep) or any(float(r["beta"])!=1 for r in manifest):
        raise ValueError("unexpected controller configuration")
    cases=actual
failed=[]
for name,mode,factor in cases:
    status=int((root/f"{name}.status").read_text())
    if status not in (0,2):
        failed.append(name)
        report[name]=dict(status=status,complete=False)
        continue
    with (root/f"{name}.csv").open() as f:
        rows = list(csv.DictReader(f))
    if len(rows)!=800 or any(r["residual_model"]!=mode or r["mpc_backend"]!="ocs2" for r in rows):
        raise ValueError("incomplete trace or wrong controller")
    if mode=="nominal":
        trace=hashlib.sha256()
        for row in rows:
            trace.update(json.dumps({k:v for k,v in row.items() if k!="mpc_us"},sort_keys=True).encode())
        if trace.hexdigest()!=json.loads((root/"nominal.json").read_text())["trace"]:
            raise ValueError("nominal regression mismatch")
    def values(k):
        a=np.array([float(r[k]) for r in rows])
        if not np.isfinite(a).all():
            raise ValueError(k)
        return a
    def read(suffix):
        return np.genfromtxt(root/f"{name}.csv.{suffix}.csv",delimiter=",",names=True)
    np.testing.assert_array_equal(values("time"),np.arange(800)/50)
    reference=np.column_stack([values("ref_"+axis) for axis in "xyz"])[50:]
    if mode=="nominal":
        reference0=reference
    elif "nominal" not in failed:
        np.testing.assert_array_equal(reference,reference0)
    roll=read("rollouts")
    timing=read("timing")
    np.testing.assert_array_equal(roll["tick"],np.arange(510,8001,10))
    np.testing.assert_array_equal(timing["tick"],np.arange(500,8001,10))
    active=int(mode=="learned")
    np.testing.assert_array_equal(roll["learned_seed_nodes"],50*active)
    np.testing.assert_array_equal(roll["final_nodes"],50)
    np.testing.assert_array_equal(roll["learned_linearizations"],roll["linearizations"]*active)
    if np.any(roll["linearizations"]<50) or np.any(roll["learned_flow_calls"]<50*active):
        raise ValueError("missing solver callbacks")
    if active:
        np.testing.assert_allclose(values("outlier_probability")[52:],read("online")["rho"][:-1],
                                   atol=1e-6,rtol=1e-5)
        if not np.any(values("correction_mps")>0):
            raise ValueError("no compensation")
    elif np.any(roll["learned_flow_calls"]):
        raise ValueError("unexpected learned flow")
    commands[name]=np.column_stack([values(k) for k in ("vx_cmd","vy_cmd","wz_cmd")])
    means=[float(values("error")[i:i+250].mean()*1000) for i in (300,550)]
    us=timing["control_us"]
    errors=values("error")[300:].reshape(2,250)*1000
    report[name]=dict(complete=True,factor=factor,mean_mm=means,
        overall_mm=float(errors.mean()),p95_mm=np.sort(errors,axis=1)[:,237].tolist(),
        max_mm=errors.max(axis=1).tolist(),
        max_bound=float(max(values("horizon_bound_violation"))),
        max_defect=float(max(values("horizon_defect"))),
        flow_calls=int(sum(roll["learned_flow_calls"])),linearizations=int(sum(roll["learned_linearizations"])),
        p95_ms=float(np.percentile(us,95)/1000),max_ms=float(max(us)/1000),misses=int(sum(us>20000)))
    if not np.all(us>0) or report[name]["max_bound"]>1e-5:
        raise ValueError("bad timing or bound violation")
if "nominal" in commands:
    base=report["nominal"]["overall_mm"]
    for name in commands:
        item=report[name]
        item["improvement_pct"]=100*(1-item["overall_mm"]/base)
        if name=="nominal":
            continue
        delta=np.abs(commands[name]-commands["nominal"])
        if np.any(delta[:52]>1e-8) or not np.any(delta[52:]>1e-5):
            raise ValueError("unexpected controller switch")
text=json.dumps(report,indent=2,allow_nan=False)
(root/"solver_summary.json").write_text(text+"\n")
print(text)
if failed:
    raise SystemExit("Incomplete cases: "+", ".join(failed))
