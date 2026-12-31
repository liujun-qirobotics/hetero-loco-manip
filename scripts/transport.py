"""Transport posture and guarded transition from STANCE to navigation."""
import numpy as np
from control_fixture import latest, until, skill, MotionCommand, cancel

# Pinocchio IK at level base z=.33, TCP (.39,0,.40), vertical jaws.
CARRY=np.array([0.,2.08664,-1.37936,0.,.949131,0.])


def held(c):
    if not c.payload_present or not c.bilateral or c.grounded:
        raise RuntimeError("lost payload during "+c.mode)


def posture(token,target,pitch,seconds=3.,loaded=True):
    c=latest["control"]
    start=np.array(c.arm_target)
    initial=c.pitch_target
    cmd=MotionCommand(session_id=token,mode=2)
    n=0
    def send():
        a=min(n/(seconds*50),1.)
        w=a*a*(3-2*a)
        cmd.pitch_target=initial+w*(pitch-initial)
        error=start+w*(target-start)-latest["control"].arm_target
        cmd.arm_velocity=list(np.clip(7*error,-1.,1.))
        skill.publish(cmd)
    def reached(c):
        nonlocal n
        if loaded: held(c)
        n+=1
        if n%50==0:
            print("transport",n,round(c.pitch,3),list(c.payload_xyz),flush=True)
        return (n>seconds*50 and c.mode=="stance" and abs(c.pitch-pitch)<.035
                and max(abs(latest["state"].position[12:]-target))<.035
                and max(abs(c.arm_target-target))<.012 and c.support_count==4)
    until("transport posture",reached,send,seconds+5)


def depart(token):
    posture(token,CARRY,0.)
    cmd=MotionCommand(session_id=token,mode=1)
    def walking(c):
        held(c)
        return c.mode=="walk" and not c.mpc_active
    until("transport walk",walking,lambda:skill.publish(cmd),9)
    if not cancel(token): raise RuntimeError("navigation handoff failed")


def align(token,center,yaw):
    import math
    from wrist_target import transform,Rotation
    cmd=MotionCommand(session_id=token,mode=1)
    desired=center[:2]-.44*np.array([math.cos(yaw),math.sin(yaw)])
    def error():
        p,r=transform(latest["base"].pose)
        a=r.as_euler("xyz")[2]
        return Rotation.from_euler("z",-a).apply([*(desired-p[:2]),0.])[:2],math.remainder(yaw-a,2*math.pi)
    if np.linalg.norm(error()[0])>.55: raise RuntimeError("bin outside local approach")
    def send():
        v,turn=error()
        cmd.base_velocity=list(np.clip([3.*v[0],1.2*v[1],1.6*turn],[-.12,-.12,-.25],[.235,.12,.25]))
        skill.publish(cmd)
    def aligned(c):
        held(c)
        v,turn=error()
        return np.linalg.norm(v)<.083 and abs(turn)<.09
    until("align bin",aligned,send,15)
    stand=MotionCommand(session_id=token,mode=2)
    stable=0
    def parked(c):
        nonlocal stable
        held(c)
        stable=stable+1 if c.mode=="stance" and c.support_count==4 and abs(c.pitch)<.04 and c.linear_speed<.06 else 0
        return stable>=15
    until("bin stance",parked,lambda:skill.publish(stand),12)
    print("parked bin error",error(),flush=True)
    posture(token,np.array([0.,2.20405,-1.74343,0.,1.19578,0.]),0.,1.6)
    return stand


def deposit(token,pub,center):
    from wrist_target import transform
    from whole_body_interfaces.msg import MpcGoal
    from grasp_fixture import READY
    p,r=transform(latest["tcp"].pose)
    held(latest["control"])
    if np.linalg.norm(p[:2]-center[:2])>.085 or p[2]<center[2]+.068:
        raise RuntimeError("unsafe release pose")
    goal=MpcGoal(session_id=token,mode=2,position=p.tolist(),
                 orientation_wxyz=np.roll(r.as_quat(),1).tolist(),guided=True,
                 arm_reference=list(latest["control"].arm_target))
    stable=0
    def inside(c):
        nonlocal stable
        x=np.array(c.payload_xyz)
        ok=not c.bilateral and not c.grounded and .06<x[2]<center[2]-.05 and np.linalg.norm(x[:2]-center[:2])<.145
        stable=stable+1 if ok else 0
        return stable>=35
    until("inside bin",inside,lambda:pub.publish(goal),5)
    print("bin landing",latest["control"].payload_xyz,flush=True)
    posture(token,READY,0.,loaded=False)
