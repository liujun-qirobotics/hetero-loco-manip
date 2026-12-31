"""Shared approach, braking and stance handoff for the ROS skill and regression."""
import math
from control_fixture import MotionCommand,latest,skill,until
from whole_body_interfaces.msg import MpcGoal


STOP_DISTANCE = .03
STOP_SPEED = .06
STOP_YAW = math.radians(5)


def log_pose(label):
    pose=latest["base"].pose
    p,q=pose.position,pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    print(f"{label} xyz=({p.x:.4f},{p.y:.4f},{p.z:.4f}) yaw={yaw:.4f} "
          f"arm={[round(v,4) for v in latest['state'].position[12:18]]}",flush=True)


def approach(token,plan,pub,prepare,yaw_error=None,*,stop_distance=STOP_DISTANCE):
    motion = MotionCommand(session_id=token, mode=1)
    samples = []
    until("activation", lambda c: c.mode=="walk" and c.owner=="skill",lambda:skill.publish(motion))
    until("settle",lambda c: samples.append(c) or len(samples)>=50,lambda:skill.publish(motion))
    working_pose=None
    if prepare:
        from grasp_fixture import ready
        working_pose=ready(token)
    log_pose("before approach")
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
        yaw = abs(yaw_error()) if yaw_error is not None else 0.
        ready_to_brake = remaining < stop_distance and yaw < STOP_YAW and c.linear_speed < STOP_SPEED
        if len(history)%5==1 or ready_to_brake:
            vx,vy,wz=c.base_velocity
            print(f"approach t={c.sim_time:.3f} remaining={remaining:.4f} "
                  f"cmd_xy={math.hypot(vx,vy):.4f} measured_3d={c.linear_speed:.4f} "
                  f"vx={vx:.4f} vy={vy:.4f} wz={wz:.4f} yaw_error={yaw:.4f} "
                  f"brake={ready_to_brake}",flush=True)
        return ready_to_brake

    until("approached",reached,lambda:pub.publish(goal),timeout=15)
    log_pose("before brake")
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
    log_pose("after parking")
    return working_pose,history,hold
