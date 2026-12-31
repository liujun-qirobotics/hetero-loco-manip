"""Guide response and Cartesian helix via the public skill channel, flat scene."""
import csv
import json
import math
import sys
from pathlib import Path
from statistics import mean

from control_fixture import (MotionCommand, cancel, latest, node, rclpy, skill,
                             start, until)
from whole_body_interfaces.msg import MpcGoal

out = Path(sys.argv[2])
laps, preview = map(int, sys.argv[3:5])
goals = node.create_publisher(MpcGoal, "wbc/input/mpc_goal", 1)
summary = {"preview": bool(preview), "laps": laps, "response": {}, "tracking": []}
token = None


def record(label, c):
    if c.owner != "skill" or c.reason in ("mpc_failure", "invalid_goal", "timeout"):
        raise RuntimeError(f"{label}: {c.owner} {c.reason}")
    if c.mode == "walk" and abs(c.pitch_target) > 1e-6:
        raise RuntimeError("walk with pitch command")
    if c.mpc_active and (c.mpc_bound_violation > 1e-5 or c.mpc_defect > .001):
        raise RuntimeError("MPC constraint violation")
    pos = latest["base"].pose.position
    writer.writerow([label, c.sim_time, c.mode, pos.x, pos.y, pos.z,
                     *c.base_velocity, c.pitch_target, c.pitch, c.support_count,
                     *c.mpc_reference_xyz, c.mpc_position_error, c.mpc_orientation_error,
                     c.mpc_ms, c.mpc_active, *latest["state"].position[12:]])


def response(label, vx=0., pitch=None, duration=2.4):
    mode = "walk" if pitch is None else "stance"
    cmd = MotionCommand(session_id=token, mode=1 if pitch is None else 2,
                        base_velocity=[vx, 0., 0.], pitch_target=pitch or 0.)
    samples = []

    def observe(c):
        record(label, c)
        if c.mode != mode:
            samples.clear()
            return False
        samples.append((c.sim_time, latest["base"].pose.position.x, c.pitch_target, c.pitch))
        return samples[-1][0]-samples[0][0] >= duration

    until(label, observe, lambda: skill.publish(cmd), timeout=14)
    tail = [r for r in samples if r[0] >= samples[-1][0]-.6]
    if len(tail) < 2 or tail[-1][0] <= tail[0][0]:
        raise RuntimeError("insufficient response samples")
    metrics = dict(vx_request=vx, world_vx=(tail[-1][1]-tail[0][1])/(tail[-1][0]-tail[0][0]),
                   pitch_request=pitch, pitch_applied=mean(r[2] for r in tail),
                   pitch_measured=mean(r[3] for r in tail))
    summary["response"][label] = metrics
    print(metrics, flush=True)


def prepare(c):
    record("prepare", c)
    # Same nominal arm configuration as the legacy helix test.
    error = [q-r for q, r in zip([0., .70, -1.35, 0., .35, 0.], c.arm_target)]
    rates = [min(.75, max(-.75, 4.*e)) for e in error]
    skill.publish(MotionCommand(session_id=token, mode=1, arm_velocity=rates))
    return c.mode == "walk" and max(map(abs, error)) < .005


def helix():
    pose = latest["tcp"].pose
    p, q = pose.position, pose.orientation
    if p.z < .33:
        raise RuntimeError("helix start too low for 0.30 m vertical excursion")
    goal = MpcGoal(session_id=token, mode=1, orientation_wxyz=[q.w, q.x, q.y, q.z])
    duration = 5.*laps
    start_time = latest["control"].sim_time
    series = [[] for _ in range(laps)]

    def point(t):
        t = min(t, duration)
        a = 2*math.pi*t/5.
        return [p.x-.2*t, p.y+.15*math.sin(a), p.z+.15*(math.cos(a)-1.)]

    def send(t):
        goal.position = point(t)
        if preview:
            goal.future_xyz = [x for i in range(1, 31) for x in point(t+i*.02)]
        goals.publish(goal)

    def observe(c):
        record("helix", c)
        if c.mpc_active and c.mode == "walk":
            # Bin by the actual current reference, independent of ROS delivery jitter.
            t_ref = (p.x-c.mpc_reference_xyz[0])/.2
            if t_ref >= duration-1e-6:
                return True
            series[max(0, int((t_ref+1e-8)/5))].append(c)
        send(c.sim_time-start_time+.02)
        return False

    send(0.)
    until("helix", observe, timeout=duration*3+10)
    for lap, group in enumerate(series, 1):
        if not group:
            raise RuntimeError("no tracking samples for lap")
        mm = sorted(1000*c.mpc_position_error for c in group)
        stats = dict(lap=lap, samples=len(mm), mean_mm=mean(mm),
                     p95_mm=mm[math.ceil(.95*len(mm))-1], max_mm=max(mm),
                     mean_angle_rad=mean(c.mpc_orientation_error for c in group),
                     solves_over_20ms=sum(c.mpc_ms > 20 for c in group))
        summary["tracking"].append(stats)
        print(stats, flush=True)


with (out/"trace.csv").open("w", buffering=1) as stream:
    writer = csv.writer(stream)
    writer.writerow("stage,t,mode,x,y,z,vx_ref,vy_ref,wz_ref,pitch_ref,pitch,feet,gx,gy,gz,error_m,error_rad,solve_ms,mpc,j1,j2,j3,j4,j5,j6".split(","))
    try:
        until("ready", lambda c: c.mode == "hold", timeout=15)
        token = start()
        until("prepare", prepare, timeout=12)
        response("forward", vx=.20)
        response("backward", vx=-.20)
        response("down", pitch=.22)
        response("up", pitch=-.22, duration=3.)
        response("level", pitch=0.)
        response("settle", duration=1.)
        helix()
        response("stop", pitch=0., duration=1.)
        if not cancel(token):
            raise RuntimeError("could not release skill session")
        token = None
        until("recover", lambda c: c.mode == "walk" and not c.mpc_active, timeout=8)
        summary["complete"] = True
    finally:
        (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
        if token and rclpy.ok():
            cancel(token)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
