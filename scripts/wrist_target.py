"""Convert Deploy GG-CNN optical measurements at exposure time to world TCP."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def transform(pose):
    p,q=pose.position,pose.orientation
    return np.array([p.x,p.y,p.z]), Rotation.from_quat([q.x,q.y,q.z,q.w])


def lock(d,request,started,now,poses,prior,insertion):
    if not isinstance(d,dict) or any(request[k]!=d.get(k) for k in ("request_id","mode","label")):
        raise ValueError("wrong detection request")
    if d.get("reason")!="candidate" or d["frame"]!="wrist_camera_optical_frame":
        raise ValueError(str(d.get("reason")))
    t=int(d["stamp_ns"])
    if not poses or t<started or not 0<=now-t<=400000000:
        raise ValueError("stale image")
    stamp,pose=min(poses,key=lambda pair: abs(pair[0]-t))
    if abs(stamp-t)>40000000:
        raise ValueError("missing wrist pose")
    if request["label"]=="blue_can":
        if d["method"]!="blue_can": raise ValueError("wrong detector")
    elif not .20<=d["confidence"]<=1:
        raise ValueError("low confidence")
    if not .3<=d["score"]<=1 or not 0<d["opening_m"]<=.08:
        raise ValueError("invalid grasp")
    point=np.asarray(d["grasp_xyz_m"],dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all() or not .175<=point[2]<=1.5:
        raise ValueError("invalid depth")
    x,y,z=point
    tcp,r=transform(pose)
    # MJCF end_effector -> wrist_rgbd, corrected for the 0.789 mm TCP offset.
    world=tcp+r.apply([z-.150789,-x,.07-y])
    world[2]-=insertion
    if np.linalg.norm(world-prior)>.09 or world[2]<.02:
        raise ValueError("detection disagrees with map")
    a=float(d["delta_roll_rad"])
    if not math.isfinite(a): raise ValueError("invalid jaw angle")
    jaw=r.apply([0,math.cos(a),math.sin(a)])
    if math.hypot(*jaw[:2])<.1: raise ValueError("vertical jaw")
    yaw=math.remainder(math.atan2(-jaw[0],jaw[1]),math.pi)
    return world,yaw
