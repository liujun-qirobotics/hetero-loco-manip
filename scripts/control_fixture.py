"""Common ROS 2 connections for isolated MuJoCo integration tests."""
import csv
import math
import sys
import time
import rclpy
from geometry_msgs.msg import Twist, PoseStamped
from legged_wbc_interfaces.msg import RobotState, JointCommand, ManualCommand
from legged_wbc_interfaces.srv import SkillSession
from whole_body_interfaces.msg import MotionCommand, ControlState
from std_srvs.srv import SetBool

rclpy.init()
node = rclpy.create_node("control_test", namespace=sys.argv[1])
latest = {}
trace = []

for key, typ, topic in [
    ("tcp", PoseStamped, "sim/tcp_pose"),
    ("state", RobotState, "wbc/robot_state"), ("cmd", JointCommand, "wbc/joint_command"),
    ("base", PoseStamped, "sim/base_pose"), ("control", ControlState, "wbc/control_state")
]:
    def receive(msg, name=key):
        latest[name] = msg
        if name == "control" and msg.mode == "stance" and "base" in latest:
            pos = latest["base"].pose.position
            trace.append((msg.pitch_target, msg.pitch, pos.x, pos.y, pos.z, msg.support_count))
    node.create_subscription(typ, topic, receive, 1)
nav = node.create_publisher(Twist, "cmd_vel", 1)
manual = node.create_publisher(ManualCommand, "wbc/input/manual", 1)
skill = node.create_publisher(MotionCommand, "wbc/input/motion", 1)
session = node.create_client(SkillSession, "wbc/skill_session")
stop = node.create_client(SetBool, "wbc/stop")


def call(client, req):
    assert client.wait_for_service(timeout_sec=2)
    f = client.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=2)
    assert f.done()
    return f.result()


def until(label, test, send=lambda: None, timeout=5):
    end = time.monotonic() + timeout
    due = 0
    prev = latest.get("control")
    while time.monotonic() < end:
        if time.monotonic() >= due:
            send()
            due = time.monotonic() + .04
        rclpy.spin_once(node, timeout_sec=.01)
        c = latest.get("control")
        if len(latest) != 5 or c is prev:
            continue
        prev = c
        if c.mode in ("stance", "recover", "release"):
            assert not any(c.base_velocity)
        if test(c):
            print(label, c.owner, c.mode, round(c.pitch, 3), flush=True)
            return
    raise RuntimeError(f"{label}: {latest.get('control')}")


def start():
    reply = call(session, SkillSession.Request(operation=1))
    assert reply.accepted and reply.session_id
    return reply.session_id


def cancel(token):
    return call(session, SkillSession.Request(operation=2, session_id=token)).accepted
