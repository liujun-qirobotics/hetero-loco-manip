"""Nav2 on the residential occupancy grid, using MuJoCo planar localization."""
import math
import sys
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from ament_index_python.packages import get_package_share_directory


def params():
    with open(get_package_share_directory('nav2_bringup')+'/params/nav2_params.yaml') as file:
        cfg=yaml.safe_load(file)
    for entry in cfg.values():
        if 'ros__parameters' in entry: entry['ros__parameters']['use_sim_time']=False
    for name in ['global_costmap','local_costmap']:
        p=cfg[name][name]['ros__parameters']
        p.update(use_sim_time=False,plugins=['static_layer','inflation_layer'],
                 robot_radius=.27,transform_tolerance=.5)
        p['static_layer']=dict(plugin='nav2_costmap_2d::StaticLayer',map_subscribe_transient_local=True)
        p['inflation_layer']['inflation_radius']=.37
    c=cfg['controller_server']['ros__parameters']
    c.update(min_theta_velocity_threshold=0.,min_x_velocity_threshold=0.)
    c['general_goal_checker'].update(xy_goal_tolerance=.125,yaw_goal_tolerance=.085)
    c['progress_checker'].update(required_movement_radius=.08,movement_time_allowance=18.)
    c['FollowPath']=dict(plugin="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        desired_linear_vel=.25,lookahead_dist=.50,rotate_to_heading_angular_vel=.40,
        rotate_to_heading_min_angle=.55,max_angular_accel=6.,transform_tolerance=.4,
        min_approach_linear_velocity=.11,approach_velocity_scaling_dist=.34,
        regulated_linear_scaling_min_speed=.12)
    s=cfg['velocity_smoother']['ros__parameters']
    s.update(max_velocity=[.28,.15,.48],min_velocity=[-.20,-.15,-.48],
             max_accel=[.5,.5,.9],max_decel=[-.5,-.5,-.9])
    print(yaml.safe_dump(cfg))


class Localization(Node):
    def __init__(self):
        super().__init__('sim_localization')
        self.tf=TransformBroadcaster(self)
        self.static=StaticTransformBroadcaster(self)
        t=TransformStamped()
        t.header.frame_id='map'
        t.header.stamp=self.get_clock().now().to_msg()
        t.child_frame_id='odom'
        t.transform.rotation.w=1.
        self.static.sendTransform(t)
        self.pub=self.create_publisher(Odometry,'odom',5)
        self.history=[]
        self.create_subscription(PoseStamped,'sim/base_pose',self.pose,1)

    def pose(self,msg):
        if msg.header.frame_id!='world': return
        t=TransformStamped()
        t.header.stamp=msg.header.stamp
        t.header.frame_id='odom'
        t.child_frame_id='base_link'
        p,q=msg.pose.position,msg.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        t.transform.translation.x=p.x
        t.transform.translation.y=p.y
        t.transform.rotation.z=math.sin(yaw/2)
        t.transform.rotation.w=math.cos(yaw/2)
        self.tf.sendTransform(t)
        odom=Odometry(header=t.header,child_frame_id=t.child_frame_id)
        odom.pose.pose.position.x=p.x
        odom.pose.pose.position.y=p.y
        odom.pose.pose.orientation=t.transform.rotation
        now=rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        self.history.append((now,p.x,p.y,yaw))
        self.history=self.history[-9:]
        ts,x,y,a=self.history[0]
        dt=(now-ts)*1e-9
        if dt>0:
            u=odom.twist.twist
            u.linear.x=((p.x-x)*math.cos(yaw)+(p.y-y)*math.sin(yaw))/dt
            u.linear.y=((p.y-y)*math.cos(yaw)-(p.x-x)*math.sin(yaw))/dt
            u.angular.z=math.remainder(yaw-a,2*math.pi)/dt
        self.pub.publish(odom)


if __name__=='__main__':
    if '--params' in sys.argv: params()
    else:
        rclpy.init()
        try: rclpy.spin(Localization())
        except KeyboardInterrupt: pass
