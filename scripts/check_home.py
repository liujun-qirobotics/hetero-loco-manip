"""Single-object residential workflow with QiNav leaves and actual Nav2."""
import os
import sys
import time
import math
from pathlib import Path
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from whole_body_interfaces.msg import ControlState

root=Path(os.environ.get("QINAV_WS","/home/ub/xjy/QiNav_ws"))/"src"
sys.path[:0]=[str(root/p) for p in ("qi_servers/nav_server","nav2d_core","nav_goal_occupy")]
from nav_server.workflow.skills.manipulation import Manipulation,Status
from nav_server.workflow.skills.goto import GotoWithProgress
from nav2d_core.bt_node_navigation_to_pose import NavigateToPoseBt

rclpy.init()
node=rclpy.create_node("home_workflow")
pub=node.create_publisher(String,"workflow_status",5)
state={}
def control(msg):
    state['control']=msg
    if state.get('carrying'):
        state['samples']+=1
        if not msg.bilateral or msg.grounded: state['lost']=True
        state['min_z']=min(state['min_z'],msg.payload_xyz[2])
node.create_subscription(ControlState,"wbc/control_state",control,5)
node.create_subscription(PoseStamped,"sim/base_pose",lambda m:state.update(base=m.pose),1)


def tick(leaf,timeout):
    end=time.monotonic()+timeout
    leaf.tick_once()
    while leaf.status==Status.RUNNING:
        if time.monotonic()>end or state.get('lost'):
            leaf.stop(Status.INVALID)
            raise RuntimeError("timeout or dropped payload")
        rclpy.spin_once(node,timeout_sec=.025)
        leaf.tick_once()
    print(leaf.name,leaf.status,state.get("base"),flush=True)
    if leaf.status!=Status.SUCCESS:
        raise RuntimeError(str(getattr(leaf,"error",""))+str(leaf.result.result() if getattr(leaf,"result",None) else ""))


def goto(name,x,y,yaw):
    p=PoseStamped()
    p.header.frame_id='map'
    p.pose.position.x=x
    p.pose.position.y=y
    p.pose.orientation.z=math.sin(yaw/2)
    p.pose.orientation.w=math.cos(yaw/2)
    inner=NavigateToPoseBt(name,p,node,pub)
    leaf=GotoWithProgress(name,inner,None,pub,settle_sec=.6)
    leaf.setup()
    tick(leaf,65)
    # QiNav can complete the wrapper even after the Nav2 action aborted.
    result=inner._result_future
    if (inner.status!=Status.SUCCESS or inner.failure_reason or result is None
            or not result.done() or result.result().status!=GoalStatus.STATUS_SUCCEEDED):
        raise RuntimeError(f"navigation failed at {name} {inner.failure_reason}")
    pos=state["base"].position
    if math.hypot(pos.x-x,pos.y-y)>.16: raise RuntimeError("missed navigation waypoint")


def action(kind,params):
    tick(Manipulation(kind,kind,params,node,pub,None),80)


try:
    start=time.monotonic()
    while time.monotonic()-start<6:
        rclpy.spin_once(node,timeout_sec=.05)
    goto("pickup",0.,0.,0.)
    target=dict(object_id="Can_01",object_position=[.8,0.,.05])
    action("ApproachObject",dict(**target,target_yaw=0.))
    action("GraspObject",target)
    state.update(carrying=True,min_z=1.,samples=0)
    goto("bin",.90,1.55,math.pi/2)
    action("ApproachObject",dict(object_id="TrashBin_01",object_position=[.9,2.18,.30],target_yaw=math.pi/2))
    state['carrying']=False
    if state["samples"]<150 or state["min_z"]<.20: raise RuntimeError("insufficient carry evidence")
    print("carry samples",state["samples"],"minimum height",state["min_z"],flush=True)
    action("PlaceObject",dict(object_id="Can_01"))
    print("final payload",state["control"].payload_xyz,flush=True)
    x,y,z=state["control"].payload_xyz
    if not (.06<z<.25 and math.hypot(x-.90,y-2.18)<.145):
        raise RuntimeError("payload did not remain in bin")
finally:
    node.destroy_node()
    rclpy.shutdown()
