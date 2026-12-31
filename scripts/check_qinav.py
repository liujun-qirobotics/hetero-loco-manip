"""Run the unmodified QiNav manipulation leaves in an isolated ROS domain."""
import os
import sys
import rclpy
from std_msgs.msg import String

sys.path.insert(0,os.path.join(os.getenv("QINAV_WS","/home/ub/xjy/QiNav_ws"),
                               "src/qi_servers/nav_server"))
from nav_server.workflow.skills.manipulation import Manipulation, Status

rclpy.init()
node=rclpy.create_node("qinav_leaf_test")
pub=node.create_publisher(String,"test_status",5)
target=dict(object_id="Can_01",object_position=[.8,0.,.05])
try:
    for kind,params in [
        ("ApproachObject",dict(**target,target_yaw=0.)),
        ("GraspObject",target),
        ("PlaceObject",dict(object_id="Can_01")),
        ("MoveEndEffector",dict(target_pose=[.45,0.,.55,1.,0.,0.,0.],duration_sec=2.))
    ]:
        leaf=Manipulation(kind,kind,params,node,pub,None)
        leaf.tick_once()
        while leaf.status==Status.RUNNING:
            rclpy.spin_once(node,timeout_sec=.025)
            leaf.tick_once()
        print(kind,leaf.status,flush=True)
        if leaf.status!=Status.SUCCESS:
            raise RuntimeError(leaf.error or str(leaf.result.result() if leaf.result else "server unavailable"))
finally:
    node.destroy_node()
    rclpy.shutdown()
