"""Shared approach, braking and stance handoff for the ROS skill and regression."""
import math
from control_fixture import MotionCommand,latest,skill,until
from whole_body_interfaces.msg import MpcGoal


def approach(token,plan,pub,prepare,yaw_error=None,brake_speed=.18):
    motion = MotionCommand(session_id=token, mode=1)
    samples = []
    until("activation", lambda c: c.mode=="walk" and c.owner=="skill",lambda:skill.publish(motion))
    until("settle",lambda c: samples.append(c) or len(samples)>=50,lambda:skill.publish(motion))
    working_pose=None
    if prepare:
        from grasp_fixture import ready
        working_pose=ready(token)
    goal = MpcGoal(session_id=token,mode=1,park=True,parking_xy_yaw=plan.parking,
                   position=plan.approach_position,orientation_wxyz=plan.approach_orientation_wxyz)
    history = []

    def reached(c):
        if c.reason in ("mpc_failure","invalid_goal","timeout"):
            raise RuntimeError(c.reason)
        if not c.mpc_active:
            return False
        p = latest["base"].pose.position
        remaining = math.hypot(p.x-plan.parking[0],p.y-plan.parking[1])
        history.append([p.x,p.y,remaining,*c.base_velocity,c.pitch,*latest["state"].position[12:].tolist()])
        if len(history)%25==0:
            print("approach", [round(v,4) for v in history[-1]],flush=True)
        return remaining<.045 and (yaw_error is None or abs(yaw_error())<.12) and c.linear_speed<brake_speed

    until("approached",reached,lambda:pub.publish(goal),timeout=10)
    brake = MotionCommand(session_id=token,mode=1)
    settling = []
    until("brake",lambda c: settling.append(c) or len(settling)>=45,lambda:skill.publish(brake))
    hold = MotionCommand(session_id=token,mode=2)
    stable = []
    def parked(c):
        if c.mode!="stance" or c.support_count!=4 or c.linear_speed>=.06 or c.angular_speed>=.20:
            stable.clear()
        else:
            stable.append(c)
        return len(stable)>=12

    until("parked",parked,lambda:skill.publish(hold),timeout=9)
    return working_pose,history,hold
