import os
import rclpy
from rclpy.action import ActionClient
from legged_skill_interfaces.action import ApproachObject, GraspObject, PlaceObject, MoveEndEffector

rclpy.init()
node=rclpy.create_node("skill_test",namespace=os.environ["SKILL_NAMESPACE"])


def wait(future,seconds):
    rclpy.spin_until_future_complete(node,future,timeout_sec=seconds)
    assert future.done()
    return future.result()


def run(kind,name,goal,expected=0,cancel=False):
    client=ActionClient(node,kind,"skills/"+name)
    assert client.wait_for_server(timeout_sec=15)
    handle=wait(client.send_goal_async(goal),5)
    assert handle.accepted
    if cancel: assert wait(handle.cancel_goal_async(),3).goals_canceling
    result=wait(handle.get_result_async(),60)
    print(name,result.status,result.result,flush=True)
    assert result.result.result_code==expected and result.status=={0:4,2:5}.get(expected,6)
    client.destroy()
    return result.result.message


target=dict(object_id="Can_01",object_position=[.8,0.,.05])
run(ApproachObject,"approach_object",ApproachObject.Goal(**target))
case=os.environ["CASE"]
if case=="carry":
    run(GraspObject,"grasp_object",GraspObject.Goal(**target))
    from check_transport import walk
    walk(node)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit
message=run(GraspObject,"grasp_object",GraspObject.Goal(**target),0 if case=="normal" else 6)
if case=="normal":
    run(PlaceObject,"place_object",PlaceObject.Goal(object_id="Can_01"))
elif case=="miss":
    assert "missing bilateral" in message
else:
    assert "vision timeout" in message
run(PlaceObject,"place_object",PlaceObject.Goal(object_id="Can_01"),5)
run(MoveEndEffector,"move_end_effector",MoveEndEffector.Goal(),5)
run(MoveEndEffector,"move_end_effector",MoveEndEffector.Goal(target_pose=[.45,0.,.55,1.,0.,0.,0.],duration_sec=4.),2,True)
if case=="normal":
    run(MoveEndEffector,"move_end_effector",MoveEndEffector.Goal(target_pose=[.45,0.,.55,1.,0.,0.,0.],duration_sec=2.))
node.destroy_node()
rclpy.shutdown()
