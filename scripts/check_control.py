"""Control handoff test with optional stance capture."""
from control_fixture import (csv, sys, math, nav, manual, skill, latest, trace,
    session, stop, node, rclpy, until, call, start, cancel, Twist,
    MotionCommand, ManualCommand, SkillSession, SetBool)

until("ready", lambda c: c.mode == "hold")
assert not any(latest["control"].arm_target)
tcp = latest["tcp"]
assert tcp.header.frame_id == "world"
quat = tcp.pose.orientation
assert abs(math.hypot(quat.w, quat.x, quat.y, quat.z)-1) < 1e-8
tip = tcp.pose.position
assert all(math.isfinite(v) for v in (tip.x,tip.y,tip.z))
print(f"Initial world TCP: {tip.x:.4f}, {tip.y:.4f}, {tip.z:.4f} m", flush=True)
assert max(abs(q) for q in latest["state"].position[12:]) < .02
expected = [leg+"_"+part+"_joint" for leg in ("FR","FL","RR","RL")
            for part in ("hip","thigh","calf")] + [f"joint{i}" for i in range(1,7)]
assert latest["state"].joint_names == latest["cmd"].joint_names == expected
assert all(math.isfinite(t) for t in latest["cmd"].effort_ff)
x0 = latest["base"].pose.position.x
v = Twist()
v.linear.x = .2
drive = lambda: nav.publish(v)
until("navigate", lambda c: c.owner == "navigation" and latest["base"].pose.position.x > x0+.13, drive)
until("timeout", lambda c: c.reason == "timeout" and not any(c.base_velocity))
token = start()
u = MotionCommand(session_id=token, mode=1)
u.arm_velocity[1] = .15
send = lambda: (skill.publish(u), drive())
until("arm servo", lambda c: c.owner == "skill" and latest["state"].position[13] > .07, send)
u.arm_velocity[1] = 0.
u.mode = 2
u.pitch_target = .12
until("pitch", lambda c: c.mode == "stance" and c.support_count == 4 and abs(c.pitch-.12)<.025, send, 9)

settled = []


def pitch_stable(c):
    if (c.mode != "stance" or c.support_count != 4 or c.pitch_target != .12
            or abs(c.pitch-.12) >= .02):
        settled.clear()
        return False
    settled.append(c.pitch)
    return len(settled) >= 11


until("pitch settled", pitch_stable, send)
print(f"11 samples at 50 Hz, pitch range {min(settled):.4f} to {max(settled):.4f} rad")
if len(sys.argv) > 2:
    until("stance hold", lambda c: len(trace) >= 150, send)
    with open(sys.argv[2], "w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["reference", "pitch", "x", "y", "z", "feet"])
        writer.writerows(trace)
assert not cancel("invalid")
assert cancel(token)
until("cancel and recover", lambda c: c.mode == "walk" and c.owner=="idle", lambda: skill.publish(u), 8)
u.session_id = start()
u.mode = 1
u.pitch_target = 0.
u.base_velocity[0] = .1
until("resume", lambda c: c.owner=="skill" and c.base_velocity[0]>.08, send)
m = ManualCommand(active=True)
m.base_velocity[1] = .1
until("takeover", lambda c: c.owner=="manual" and c.base_velocity[1]>.06, lambda: (manual.publish(m),send()))
assert not cancel(u.session_id)
until("manual timeout", lambda c: c.reason=="timeout" and not any(c.base_velocity))
token = start()
u.session_id = token
until("skill heartbeat", lambda c: c.owner=="skill" and c.base_velocity[0]>.05, send)
until("lease expired", lambda c: c.reason=="timeout" and c.owner=="idle")
assert not cancel(token)
until("walk again", lambda c: c.base_velocity[0]>.15,drive)
assert call(stop, SetBool.Request(data=True)).success
until("stop", lambda c: c.reason=="estop" and not any(c.base_velocity),drive)
assert not call(session, SkillSession.Request(operation=1)).accepted
assert call(stop, SetBool.Request(data=False)).success
until("reset", lambda c: c.reason=="reset")
node.destroy_node()
rclpy.shutdown()
