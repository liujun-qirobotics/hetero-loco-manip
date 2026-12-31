import time
import rclpy
from geometry_msgs.msg import Twist,PoseStamped
from whole_body_interfaces.msg import ControlState


def walk(node):
    pub=node.create_publisher(Twist,"cmd_vel",1)
    samples=[]
    xs=[]
    node.create_subscription(PoseStamped,"sim/base_pose",lambda m:xs.append(m.pose.position.x),1)
    node.create_subscription(ControlState,"wbc/control_state",samples.append,1)
    end=time.monotonic()+15
    while len(samples)<400 and time.monotonic()<end:
        msg=Twist()
        if len(samples)<320: msg.linear.x=.25
        pub.publish(msg)
        rclpy.spin_once(node,timeout_sec=.02)
        if samples and len(samples)%50==0: print(len(samples),samples[-1].payload_xyz,flush=True)
    assert len(samples)>=400 and xs[-1]-xs[0]>.75
    assert all(c.bilateral and not c.grounded and c.mode=="walk" for c in samples)
    print("carried",xs[-1]-xs[0],"min z",min(c.payload_xyz[2] for c in samples))
