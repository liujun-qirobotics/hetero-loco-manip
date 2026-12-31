"""Known world TCP goal. The payload measurements are used only for verification."""
import numpy as np
from control_fixture import latest, until, skill, MotionCommand
from whole_body_interfaces.msg import MpcGoal


# Offline Pinocchio IK at z=.33, pitch=0, level world TCP.
READY=np.array([0.,1.776,-.587,0.,-1.10,0.])


def ready(token):
    target=READY
    cmd=MotionCommand(session_id=token,mode=1)
    ticks=[]
    def send():
        a=min(len(ticks)/130,1.)
        cmd.arm_velocity=list(np.clip(6*(target*a*a*(3-2*a)-latest["control"].arm_target),-1.35,1.35))
        skill.publish(cmd)
    until("wbc ready",lambda c:ticks.append(c) or (len(ticks)>210 and max(abs(latest["state"].position[12:]-target))<.04),send,timeout=7)
    base=latest["base"].pose
    p=latest["tcp"].pose.position
    q=base.orientation
    v=np.array([q.x,q.y,q.z])
    delta=np.array([p.x-base.position.x,p.y-base.position.y,p.z-base.position.z])
    local=delta+2*np.cross(v,np.cross(v,delta)-q.w*delta)
    measured=[local[0],local[1],p.z]
    print("WBC link0 xy, world z",measured,flush=True)
    if np.linalg.norm(np.array(measured)-[.45,0.,.578])>=.02:
        raise RuntimeError("ready pose error")
    return dict(arm=latest["state"].position[12:].tolist(),position=measured)


def execute(token, pub, req, actual, pickup=False, placing=False):
    c = latest["control"]
    if not c.payload_present or (not placing and not c.grounded):
        raise RuntimeError("missing payload or support")
    initial = c.payload_xyz[2]
    banana = c.payload_id=="Banana_01"
    start_pitch=c.pitch_target
    goal = MpcGoal(session_id=token,mode=2,guided=True,pitch_reference=actual.pitch,orientation_wxyz=req.orientation_wxyz)
    rows = []
    pose=latest["tcp"].pose
    xyz=np.array([pose.position.x,pose.position.y,pose.position.z])
    rot=pose.orientation
    quat=np.array([rot.w,rot.x,rot.y,rot.z])
    if np.dot(quat,req.orientation_wxyz)<0: quat=-quat
    arm=np.array(latest["state"].position[12:])
    def phase(label,height,steps,close=False):
        goal.close_gripper=close
        duration=180 if label in ("pre","lower","lift","return","retreat") else 0
        if banana and label in ("pre","lower"): duration=240
        count = 0
        stable = 0
        def send():
            a=min(count/duration,1.) if duration else 1.
            offset={"lower":req.pre_height,"lift":-req.lift_height,"return":req.lift_height,"retreat":-req.pre_height}.get(label,0.)
            goal.position=[req.position[0],req.position[1],height+offset*(1-a*a*(3-2*a))]
            q0,q1={"pre":(actual.pre_arm,actual.pre_arm),
                   "lower":(actual.pre_arm,actual.grasp_arm),
                   "close":(actual.grasp_arm,actual.grasp_arm),
                   "lift":(actual.grasp_arm,actual.lift_arm),
                   "return":(actual.lift_arm,actual.grasp_arm),
                   "release":(actual.grasp_arm,actual.grasp_arm),
                   "retreat":(actual.grasp_arm,actual.pre_arm)}[label]
            goal.arm_reference=list(np.array(q0)+(np.array(q1)-q0)*a*a*(3-2*a))
            if label=="pre":
                w=a*a*(3-2*a)
                goal.position=list(xyz+w*(goal.position-xyz))
                q=quat+w*(req.orientation_wxyz-quat)
                goal.orientation_wxyz=list(q/np.linalg.norm(q))
                goal.arm_reference=list(arm+w*(actual.pre_arm-arm))
                goal.pitch_reference=(1-w)*start_pitch+w*actual.pitch if banana else w*actual.pitch
            pub.publish(goal)
        def observe(c):
            nonlocal count,stable
            if c.reason in ("mpc_failure","timeout","invalid_goal"):
                raise RuntimeError(c.reason)
            if not c.mpc_active or c.mode!="stance":
                return False
            p=latest["tcp"].pose.position
            count+=1
            row=[label,count,p.x,p.y,p.z,c.pitch,c.mpc_position_error,c.mpc_orientation_error,*c.payload_xyz,c.bilateral,c.grounded]
            rows.append(row)
            if banana and label in ("pre","lower") and count%10==0:
                lag=max(abs(np.asarray(c.arm_target)-latest["state"].position[12:]))
                print(f"tracking {label} t={c.sim_time:.3f} tcp_z={p.z:.4f} "
                      f"pos_err={c.mpc_position_error:.4f} max_joint_lag={lag:.4f}",flush=True)
            if count%40==0:
                print(label,count,[round(x,4) for x in row[2:]],flush=True)
            ok=c.mpc_position_error<.009 and c.mpc_orientation_error<.07
            if label=="close" and count>=100 and not c.bilateral:
                raise RuntimeError("missing bilateral gripper contact")
            if close: ok=ok and c.bilateral
            if label=="lift": ok=ok and not c.grounded and c.payload_xyz[2]>initial+.06
            if label=="release": ok=ok and not c.bilateral and c.grounded
            stable=stable+1 if ok else 0
            return count>=max(steps,duration+20) and stable>=20
        until(label,observe,send,timeout=10)
    z=req.position[2]
    if not placing:
        phase("pre",z+req.pre_height,145)
        phase("lower",z,90)
        phase("close",z,40,True)
        phase("lift",z+req.lift_height,100,True)
        if pickup:
            return goal
    phase("return",z,150,True)
    phase("release",z,35)
    phase("retreat",z+req.pre_height,150)
    stow=MotionCommand(session_id=token,mode=2)
    start=np.array(latest["control"].arm_target)
    end=READY
    ticks=0
    def retract():
        a=min(ticks/200,1.)
        desired=start+(end-start)*a*a*(3-2*a)
        stow.pitch_target=actual.pitch*(1-a)
        stow.arm_velocity=list(np.clip(6*(desired-latest["control"].arm_target),-1.25,1.25))
        skill.publish(stow)
    def folded(c):
        nonlocal ticks
        ticks+=1
        return ticks>=200 and abs(c.pitch)<.04 and max(abs(latest["state"].position[12:]-end))<.04
    until("stow",folded,retract,timeout=9)
    return rows
