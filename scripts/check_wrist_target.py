"""Offline image/robot synchronization, filtering and extrinsic checks."""
from geometry_msgs.msg import Pose
from wrist_target import lock
import numpy as np

request=dict(request_id="session",mode="grasp",label="apple")
pose=Pose()
pose.orientation.w=1.
pose.position.z=.03
t=10**9
report=dict(**request,reason="candidate",frame="wrist_camera_optical_frame",
            stamp_ns=t,confidence=.65,score=.77,opening_m=.05,
            delta_roll_rad=0.,grasp_xyz_m=[.01,0.,.550789])
prior=np.array([.40,-.01,.05])


def parse(update):
    return lock({**report,**update},request,t-10**8,t+10**7,[(t,pose)],prior,.05)


xyz,yaw=parse({})
assert np.allclose(xyz,prior) and abs(yaw)<1e-10
for change in [dict(request_id="old"),dict(mode="locate"),dict(label="banana"),
               dict(frame="world"),dict(stamp_ns=t-10**9),dict(stamp_ns=t-50000000),
               dict(stamp_ns=t+10**8),dict(score=.1),dict(confidence=.05),
               dict(opening_m=.09),dict(grasp_xyz_m=[0.,0.,float("nan")]),
               dict(grasp_xyz_m=[0.,0.,.9]),dict(delta_roll_rad=float("inf"))]:
    try: parse(change)
    except ValueError: continue
    raise AssertionError(change)
print("Optical transform and invalid candidate tests passed")
