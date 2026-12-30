"""Closed loop Cartesian targets sent through the public leased skill channel."""
import csv
import json
from pathlib import Path
from statistics import mean
import sys
import math
from control_fixture import node, latest, until, start, cancel, skill, MotionCommand, rclpy
from whole_body_interfaces.msg import MpcGoal

pub = node.create_publisher(MpcGoal, "wbc/input/mpc_goal", 1)
until("ready", lambda c: c.mode == "hold")
token = start()
motion = MotionCommand(session_id=token, mode=1)
until("activation", lambda c: c.mode=="walk" and c.owner=="skill",
      lambda: skill.publish(motion))
samples = []
until("settle", lambda c: samples.append(c) or len(samples)>=50, lambda: skill.publish(motion))
goal = MpcGoal(session_id=token)
rows = []
output = open(sys.argv[2], "w", buffering=1)
writer = csv.writer(output)
writer.writerow("mode,step,position_error,rotation_error,vx,pitch_ref,pitch,arm2,x,solve_ms,violation,defect,warm,j1,j2,j3,j4,j5,j6".split(","))


def track(mode, dx, dz, count, lift=False):
    pose = latest["tcp"].pose
    goal.mode = mode
    goal.position = [pose.position.x+dx,pose.position.y,pose.position.z+dz]
    angle = .36 if mode == 1 else 1.05
    goal.orientation_wxyz = [math.cos(angle/2),0.,math.sin(angle/2),0.]
    expected = "walk" if mode==1 else "stance"
    label = "lift" if lift else expected
    series = []
    def send():
        if lift:
            a = min(len(series)/125, 1.)
            goal.position[2] = pose.position.z + dz * a*a*(3-2*a)
        pub.publish(goal)

    def observe(c):
        if c.reason in ("mpc_failure","invalid_goal","timeout"):
            raise RuntimeError(c.reason)
        if c.mode != expected or not c.mpc_active:
            return False
        if mode==2:
            assert not any(c.base_velocity)
        else:
            assert c.pitch_target == 0.
        assert c.mpc_bound_violation <= 1e-5 and c.mpc_defect <= .001
        row = [label,len(series),c.mpc_position_error,c.mpc_orientation_error,
               c.base_velocity[0],c.pitch_target,c.pitch,latest["state"].position[13],
               latest["base"].pose.position.x,c.mpc_ms,c.mpc_bound_violation,c.mpc_defect,c.mpc_warm,*latest["state"].position[12:]]
        writer.writerow(row)
        rows.append(row)
        series.append(row)
        return len(series)>=count
    until(label,observe,send,timeout=14)
    return series


walk = track(1,.34,-.07,200)
stance = track(2,.07,-.16,200)
lift = track(2,0.,.06,175,lift=True)
assert cancel(token)
until("recover",lambda c:c.mode=="walk" and not c.mpc_active,timeout=8)
output.close()
node.destroy_node()
rclpy.shutdown()

report = {}
for series in (walk,stance,lift):
    name = series[0][0]
    tail = series[-50:]
    report[name] = dict(mean_mm=1000*mean(r[2] for r in tail),
                        max_mm=1000*max(r[2] for r in tail),
                        mean_rad=mean(r[3] for r in tail),
                        max_pitch=max(r[6] for r in series),
                        warm=sum(r[12] for r in series))
report["lift"]["moving_mean_mm"] = 1000*mean(r[2] for r in lift[:125])
report["timing"] = dict(p95_ms=sorted(r[9] for r in rows)[math.ceil(.95*len(rows))-1],
                        over_20ms=sum(r[9]>20 for r in rows))
print(json.dumps(report,indent=2))
Path(sys.argv[2]).with_suffix(".json").write_text(json.dumps(report,indent=2)+"\n")
assert max(r[8] for r in walk)-walk[0][8] > .10
assert max(r[7] for r in walk)-walk[0][7] > .20
assert max(r[5] for r in stance) > .05 and max(r[6] for r in stance) > .05
assert report["walk"]["mean_mm"] < 25
assert report["stance"]["mean_mm"] < 15
assert report["lift"]["mean_mm"] < 15 and report["lift"]["moving_mean_mm"] < 25
for name in ("walk","stance","lift"):
    assert report[name]["mean_rad"] < .10 and report[name]["warm"] >= 170
