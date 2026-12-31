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
from approach_skill import approach
working_pose,history,hold=approach(token,plan,pub,sys.argv[3]=="true")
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
for axis,limit in enumerate((.18,.10,.25),start=3):
    assert max(abs(h[axis]) for h in history)<=limit+.001
assert max(math.hypot(h[3],h[4]) for h in history)<=.181
assert history[-1][2]<.03
node.destroy_node()
rclpy.shutdown()
