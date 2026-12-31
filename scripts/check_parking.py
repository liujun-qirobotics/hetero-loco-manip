"""Exercise the local planner, leased WALK MPC and measured-pose recheck."""
import json
import math
from pathlib import Path
import sys
from control_fixture import node, latest, until, start, cancel, skill, MotionCommand, call, rclpy
from whole_body_interfaces.msg import MpcGoal
from whole_body_interfaces.srv import PlanParking

service = node.create_client(PlanParking, "wbc/plan_parking")
pub = node.create_publisher(MpcGoal, "wbc/input/mpc_goal", 1)
until("ready", lambda c: c.mode=="hold")
initial_arm=latest["state"].position[12:].tolist()
req = PlanParking.Request(position=[.8,0.,.05],
                          orientation_wxyz=[math.sqrt(.5),0.,math.sqrt(.5),0.],
                          pre_height=.10,lift_height=.15)
plan = call(service,req)
print(plan.reason,plan.evaluated,plan.collision_rejections,len(plan.region)//3,list(plan.parking),plan.pitch,flush=True)
assert plan.success and len(plan.region)>=3 and plan.joint_margin>=.03
token = start()
motion = MotionCommand(session_id=token, mode=1)
samples = []
until("activation", lambda c: c.mode=="walk" and c.owner=="skill",lambda:skill.publish(motion))
until("settle",lambda c: samples.append(c) or len(samples)>=50,lambda:skill.publish(motion))
working_pose=None
if sys.argv[3]=="true":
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
    return remaining<.045 and c.linear_speed<.18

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
req.verify_only=True
actual=call(service,req)
print(actual.reason,list(actual.parking),actual.pitch,actual.max_position_error,actual.max_angle_error,flush=True)
rows=[]
if sys.argv[3]=="true":
    from grasp_fixture import execute
    assert actual.success
    rows=execute(token,pub,req,actual)
Path(sys.argv[2]).write_text(json.dumps(dict(working_pose=working_pose,initial_arm=initial_arm,grasp_trace=rows,region=list(plan.region),planned=list(plan.parking),
    goal=list(req.position),orientation_wxyz=list(req.orientation_wxyz),
    max_position_error=actual.max_position_error,max_angle_error=actual.max_angle_error,
    joint_margin=actual.joint_margin,clearance=actual.clearance,
    verified=actual.success,measured=list(actual.parking),reason=actual.reason,approach=history,
    pitch=actual.pitch,pre=list(actual.pre_arm),grasp=list(actual.grasp_arm),lift=list(actual.lift_arm)),indent=2))
assert cancel(token)
until("recover",lambda c:c.mode=="walk" and not c.mpc_active,timeout=8)
assert actual.success and actual.evaluated==1
assert actual.max_position_error<=.001 and actual.max_angle_error<=.008
assert math.dist(plan.parking[:2],actual.parking[:2]) < .045
for axis,limit in enumerate((.27,.15,.50),start=3):
    assert max(abs(h[axis]) for h in history)<=limit+.001
node.destroy_node()
rclpy.shutdown()
