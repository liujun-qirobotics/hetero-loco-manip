"""QiNav action front end. One worker owns the controller session and ROS clients."""
import json
import math
import queue
import threading
import time
import uuid
from collections import deque

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from legged_skill_interfaces.action import ApproachObject, GraspObject, PlaceObject, MoveEndEffector
from whole_body_interfaces.msg import MpcGoal
from whole_body_interfaces.srv import PlanParking
import control_fixture as io
from control_fixture import node,latest,until,skill
from approach_skill import approach, STOP_YAW
from grasp_fixture import execute
from wrist_target import transform, Rotation, lock

LABELS={"Apple_01":"apple","Banana_01":"banana","Can_01":"blue_can"}
DOWN=Rotation.from_euler("y",math.pi/2)
BANANA_MIN_RANGE=.505
VIEW_REACH=.414  # Forward TCP offset from the last successful stance geometry.



def wxyz(r):
    return np.roll(r.as_quat(),1).tolist()


class NoParkingPath(RuntimeError):
    pass


def nearby_parking(region, current, previous):
    # Region is already filtered by task heading and ordered by planner score.
    for x,y,yaw in np.asarray(region).reshape(-1,3):
        if not .04 <= math.dist(current[:2],(x,y)) <= .10:
            continue
        if math.dist(previous[:2],(x,y))<.01:
            continue
        if abs(math.remainder(yaw-current[2],2*math.pi)) <= STOP_YAW:
            return [float(x),float(y),float(yaw)]
    raise NoParkingPath("no alternative parking pose within 10 cm")


class Skills:
    def __init__(self):
        self.token=""
        self.object_id=""
        self.holding=False
        self.keep=None
        self.poses=deque(maxlen=50)
        self.reports=deque(maxlen=10)
        self.lease_time=0
        self.goal=None
        self.pub=node.create_publisher(MpcGoal,"wbc/input/mpc_goal",1)
        self.payload_target=node.create_publisher(String,"sim/payload_target",1)
        self.planner=node.create_client(PlanParking,"wbc/plan_parking")
        self.target=node.create_publisher(String,"ggcnn/target",
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(String,"ggcnn/candidate",lambda m:self.reports.append(m.data),5)
        node.create_subscription(PoseStamped,"sim/tcp_pose",lambda m:self.poses.append(
            (rclpy.time.Time.from_msg(m.header.stamp).nanoseconds,m.pose)),5)
        self.map_origin=np.array(node.declare_parameter("map_origin",[0.,0.,0.]).value)
        self.floor=node.declare_parameter("floor_z",0.).value
        self.transport=node.declare_parameter("transport",False).value
        self.objects=node.declare_parameter("deploy_objects",False).value
        self.timeout=node.declare_parameter("vision_timeout",8.).value
        self.insertion=node.declare_parameter("insertion",.05).value
        if self.map_origin.shape!=(3,) or not np.isfinite(self.map_origin).all() or not 0<self.insertion<.1:
            raise ValueError("invalid map or insertion")
        self.yaw=self.map_origin[2]
        self.map_rotation=Rotation.from_euler("z",self.yaw)

    def check(self):
        if self.goal is not None and self.goal.is_cancel_requested:
            raise InterruptedError("action canceled")
        c=latest["control"]
        if not 0 <= node.get_clock().now().nanoseconds-rclpy.time.Time.from_msg(c.header.stamp).nanoseconds < 300000000:
            raise ConnectionError("stale controller feedback")
        if self.objects and self.object_id and c.payload_id!=self.object_id:
            raise RuntimeError(f"payload changed: expected {self.object_id}, got {c.payload_id}")
        if c.owner=="manual": raise PermissionError("manual takeover")
        if c.reason=="ground_contact": raise RuntimeError("ground_contact: see simulation.log")
        if self.token and c.reason in ("mpc_failure","timeout","estop","invalid_goal","invalid"):
            raise RuntimeError(c.reason)

    def heartbeat(self):
        if isinstance(self.keep,MpcGoal): self.pub.publish(self.keep)
        elif self.keep is not None: skill.publish(self.keep)

    def finish(self):
        if self.token:
            token,self.token=self.token,""
            self.keep=None
            self.holding=False
            self.object_id=""
            try: io.cancel(token)
            except (ConnectionError,TimeoutError):
                node.get_logger().warning("Session END unconfirmed, stopped heartbeat")

    def plan(self,xyz,rotation,verify,heading=None):
        req=PlanParking.Request(position=xyz.tolist(),orientation_wxyz=wxyz(rotation),
                                pre_height=.1,lift_height=.15,verify_only=verify)
        if heading is not None:
            req.target_yaw=heading
            req.yaw_tolerance=.08
        # Keep STANCE leased while the planner evaluates a second set of poses.
        timer=None
        if self.token:
            self.heartbeat()
            timer=node.create_timer(.04,self.heartbeat)
        try:
            ans=io.call(self.planner,req)
        finally:
            if timer is not None: node.destroy_timer(timer)
        self.check()
        if not ans.success and ans.reason=="no_feasible_path":
            print(f"no_feasible_path verify={verify} evaluated={ans.evaluated} "
                  f"collision_rejections={ans.collision_rejections} see parking.log",flush=True)
            raise NoParkingPath("parking no_feasible_path")
        if not ans.success: raise RuntimeError("parking "+ans.reason)
        return req,ans

    def move(self,xyz,rotation,duration,loaded=False):
        p,r=transform(latest["tcp"].pose)
        delta=(r.inv()*rotation).as_rotvec()
        g=MpcGoal(session_id=self.token,mode=2,close_gripper=loaded)
        ticks=stable=0
        def send():
            a=min(1.,ticks/(duration*50))
            s=a*a*(3-2*a)
            g.position=(p+s*(xyz-p)).tolist()
            g.orientation_wxyz=wxyz(r*Rotation.from_rotvec(s*delta))
            self.pub.publish(g)
        def done(c):
            nonlocal ticks,stable
            if loaded:
                from transport import held
                held(c)
            if not c.mpc_active or c.mode!="stance": return False
            ticks+=1
            ok=ticks>duration*50 and c.mpc_position_error<.018 and c.mpc_orientation_error<.1
            stable=stable+1 if ok else 0
            return stable>=15
        until("move",done,send,timeout=duration+10)
        self.keep=g

    def vision(self,prior):
        request=dict(request_id=uuid.uuid4().hex,label=LABELS[self.object_id],mode="grasp",
                     roll_limit_rad=math.pi/2,grasp_confidence=.20)
        # Surface-to-centre offsets for the residential collision shapes.
        insertion={"Apple_01":.026,"Banana_01":.010}.get(self.object_id,self.insertion)
        print("vision request",self.object_id,request["request_id"],"insertion",insertion,flush=True)
        self.reports.clear()
        now=lambda:node.get_clock().now().nanoseconds
        started=now()
        self.target.publish(String(data=json.dumps(request)))
        detected=[]
        reason="no wrist frames"
        def observe(c):
            nonlocal reason
            while self.reports:
                try:
                    detected.append(lock(json.loads(self.reports.popleft()),request,started,
                                         now(),self.poses,prior,insertion))
                    return True
                except (KeyError,ValueError,TypeError,OverflowError) as e:
                    reason=str(e)
            return False
        try:
            until("vision",observe,self.heartbeat,self.timeout)
        except RuntimeError as e:
            if str(e).startswith("vision:"): raise RuntimeError("vision timeout: "+reason) from e
            raise
        finally:
            self.target.publish(String(data='{"request_id":"","label":""}'))
        return detected[0]

    def view_position(self,point,yaw):
        base,_=transform(latest["base"].pose)
        rotation=Rotation.from_euler("z",yaw)
        forward=rotation.inv().apply(point-base)[0]
        return point+rotation.apply([min(-.04,VIEW_REACH-forward),0,.34])

    def close_for_grasp(self,xyz,orientation,yaw):
        # Only after vision. Return to level with the arm stowed before walking.
        from transport import posture
        from grasp_fixture import READY
        posture(self.token,READY,0.,loaded=False)
        self.keep=io.MotionCommand(session_id=self.token,mode=2)
        _,plan=self.plan(xyz,orientation,False,yaw)
        base=latest["base"].pose.position
        if math.dist((base.x,base.y),plan.parking[:2])>.15:
            raise NoParkingPath("visual grasp requires more than 15 cm repositioning")
        def err():
            return math.remainder(transform(latest["base"].pose)[1].as_euler("xyz")[2]-yaw,2*math.pi)
        print("visual grasp reposition",list(plan.parking),flush=True)
        _,_,self.keep=approach(self.token,plan,self.pub,False,err,stop_distance=.015)
        if abs(err())>STOP_YAW: raise RuntimeError("heading error after reposition")
        base=latest["base"].pose.position
        print("grasp_range_m",math.dist((base.x,base.y),xyz[:2]),flush=True)
        # Re-establish a downward-looking wrist after the level walking posture.
        # Keep the original world-frame detection, without another inference.
        self.move(self.view_position(xyz,yaw),Rotation.from_euler("z",yaw)*
                  Rotation.from_euler("y",1.31),3.6)
        return self.plan(xyz,orientation,True)

    def run(self,kind,g):
        if self.transport and self.holding and kind==ApproachObject and g.object_id=="TrashBin_01":
            from transport import align
            center=self.map_rotation.apply(g.object_position)+[*self.map_origin[:2],self.floor]
            if not np.isfinite(center).all() or not math.isfinite(g.target_yaw) or self.token:
                raise ValueError("invalid bin goal")
            self.token=io.start()
            self.keep=align(self.token,center,self.yaw+g.target_yaw)
            # Trim the measured parking error while retaining finger force.
            p,r=transform(latest["tcp"].pose)
            delta=center[:2]-p[:2]
            distance=np.linalg.norm(delta)
            if distance>.13 or p[2]<center[2]+.068:
                raise RuntimeError("outside bin correction range")
            if distance>.05:
                target=p.copy()
                target[:2]+=delta*min(.05,distance-.04)/distance
                self.move(target,r,1.4,loaded=True)
            self.bin_center=center
            return "aligned with bin"
        if self.holding and kind!=PlaceObject: raise ValueError("already holding")
        if kind==MoveEndEffector:
            if self.token: raise ValueError("active object context")
            a=np.array(g.target_pose,dtype=float)
            if not np.isfinite(a).all() or not .98<=a[3:]@a[3:]<=1.02 or not .2<=g.duration_sec<=30:
                raise ValueError("invalid pose or duration")
            self.token=io.start()
            hold=io.MotionCommand(session_id=self.token,mode=2)
            until("stand",lambda c:c.mode=="stance",lambda:skill.publish(hold),timeout=10)
            b,r=transform(latest["base"].pose)
            mount=b+r.apply([0.,0.,.07])
            z=(a[2]-mount[2]-r.as_matrix()[2,:2]@a[:2])/r.as_matrix()[2,2]
            self.move(mount+r.apply([*a[:2],z]),r*Rotation.from_quat(np.roll(a[3:],-1)),g.duration_sec)
            self.finish()
            return "TCP reached"
        if g.object_id not in LABELS: raise ValueError("unsupported object_id")
        if kind==PlaceObject:
            if not self.holding or g.object_id!=self.object_id: raise ValueError("no matching pickup")
            if not latest["control"].bilateral: raise RuntimeError("lost grasp")
            if self.transport:
                if not self.token: raise ValueError("align with bin first")
                from transport import deposit
                deposit(self.token,self.pub,self.bin_center)
                print("verified inside bin",self.object_id,flush=True)
                self.finish()
                return "verified inside bin"
            execute(self.token,self.pub,self.req,self.actual,placing=True)
            self.finish()
            return "released on ground and retracted"
        prior=self.map_rotation.apply(g.object_position)+[*self.map_origin[:2],self.floor]
        if not np.isfinite(prior).all(): raise ValueError("invalid map position")
        if kind==ApproachObject:
            if self.token or not math.isfinite(g.target_yaw): raise ValueError("busy or invalid yaw")
            if self.objects:
                target=String(data=g.object_id)
                until("select "+g.object_id,
                      lambda c: c.payload_present and c.payload_id==g.object_id,
                      lambda: self.payload_target.publish(target),timeout=3)
            yaw=self.yaw+g.target_yaw
            req,plan=self.plan(prior,Rotation.from_euler("z",yaw)*DOWN,False,yaw)
            def err():
                return math.remainder(transform(latest["base"].pose)[1].as_euler("xyz")[2]-yaw,2*math.pi)
            if abs(math.remainder(plan.parking[2]-yaw,2*math.pi))>STOP_YAW:
                raise RuntimeError("parking yaw incompatible")
            self.token=io.start()
            self.object_id=g.object_id
            self.prior=prior
            prepare=latest["control"].mode=="hold" or max(abs(latest["control"].arm_target))<.05
            if self.objects and g.object_id=="Banana_01":
                # The observation stop does not require a ground grasp at this range.
                plan.parking=[float(prior[0]-.515*math.cos(yaw)),
                              float(prior[1]-.515*math.sin(yaw)),float(yaw)]
                _,_,self.keep=approach(self.token,plan,self.pub,prepare,err,stop_distance=.015)
                base=latest["base"].pose.position
                distance=math.dist((base.x,base.y),prior[:2])
                print("observation_range_m",distance,flush=True)
                if distance<BANANA_MIN_RANGE or abs(err())>STOP_YAW:
                    raise NoParkingPath("outside banana observation range or heading")
                return "parked for observation"
            for attempt in range(2):
                print("parking attempt",attempt+1,"goal",list(plan.parking),
                      "planned_range_m",round(math.dist(plan.parking[:2],prior[:2]),4),flush=True)
                _,_,self.keep=approach(self.token,plan,self.pub,prepare and attempt==0,err)
                base=latest["base"].pose.position
                print("parked_range_m",round(math.dist((base.x,base.y),prior[:2]),4),flush=True)
                offset=err()
                if abs(offset)>STOP_YAW: raise RuntimeError("heading error")
                heading=yaw+offset if g.object_id in ("Can_01","Apple_01") else yaw
                try:
                    self.plan(prior,Rotation.from_euler("z",heading)*DOWN,True)
                    break
                except NoParkingPath:
                    if attempt: raise
                    _,fresh=self.plan(prior,Rotation.from_euler("z",yaw)*DOWN,False,yaw)
                    base=latest["base"].pose.position
                    current=(base.x,base.y,yaw+err())
                    fresh.parking=nearby_parking(fresh.region,current,plan.parking)
                    plan=fresh
            return "parked and verified"
        if g.object_id!=self.object_id or np.linalg.norm(prior-self.prior)>.09:
            raise ValueError("approach required")
        yaw=transform(latest["base"].pose)[1].as_euler("xyz")[2]
        rotation=Rotation.from_euler("z",yaw)
        self.move(self.view_position(prior,yaw),rotation*Rotation.from_euler("y",1.31),3.6)
        xyz,angle=self.vision(prior)
        if self.objects and g.object_id=="Banana_01":
            # Minimum TCP height above the residential floor, including descent error.
            xyz[2]=max(xyz[2],self.floor+.028)
        # The round apple and can are symmetric about its vertical axis.
        if g.object_id=="Banana_01":
            # A parallel gripper permits the equivalent yaw closest to the base.
            rotation=Rotation.from_euler("z",yaw+math.remainder(angle-yaw,math.pi))
        print("visual target",xyz,angle,flush=True)
        try:
            self.req,self.actual=self.plan(xyz,rotation*DOWN,True)
        except NoParkingPath:
            if not self.objects or g.object_id!="Banana_01": raise
            self.req,self.actual=self.close_for_grasp(xyz,rotation*DOWN,yaw)
        self.keep=execute(self.token,self.pub,self.req,self.actual,pickup=True)
        self.holding=True
        if self.transport:
            from transport import depart
            depart(self.token)
            self.token=""
            self.keep=None
        return "bilateral contact and sustained lift"


def main():
    skills=Skills()
    api=rclpy.create_node("qinav_skills",namespace=node.get_namespace())
    jobs=queue.Queue()
    busy=threading.Lock()
    def accept(_):
        return GoalResponse.ACCEPT if busy.acquire(False) else GoalResponse.REJECT
    def dispatch(handle,kind):
        done=threading.Event()
        result=kind.Result()
        jobs.put((handle,kind,result,done))
        while rclpy.ok() and not done.wait(.05): pass
        try:
            if handle.is_cancel_requested:
                result.result_code=2
                handle.canceled()
            elif result.result_code: handle.abort()
            else: handle.succeed()
            return result
        finally: busy.release()
    group=ReentrantCallbackGroup()
    servers=[ActionServer(api,kind,"skills/"+name,lambda h,k=kind:dispatch(h,k),
             goal_callback=accept,cancel_callback=lambda h:CancelResponse.ACCEPT,callback_group=group)
             for kind,name in [(ApproachObject,"approach_object"),(GraspObject,"grasp_object"),
                  (PlaceObject,"place_object"),(MoveEndEffector,"move_end_effector")]]
    pool=MultiThreadedExecutor(num_threads=3)
    pool.add_node(api)
    def spin():
        try: pool.spin()
        except ExternalShutdownException: pass
    thread=threading.Thread(target=spin,daemon=True)
    thread.start()
    try:
        until("feedback",lambda c:c.mode!="warmup",timeout=15)
        io.guard=skills.check
        due=0
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.01)
            if skills.token and time.monotonic()>=due:
                c=latest["control"]
                age=node.get_clock().now().nanoseconds-rclpy.time.Time.from_msg(c.header.stamp).nanoseconds
                if not 0<=age<300000000 or time.monotonic()>skills.lease_time or c.owner!="skill" or (skills.holding and not c.bilateral):
                    skills.finish()
                else: skills.heartbeat()
                due=time.monotonic()+.04
            try: h,k,res,done=jobs.get_nowait()
            except queue.Empty: continue
            skills.goal=h
            try:
                skills.check()
                res.message=skills.run(k,h.request)
                skills.check()
                skills.lease_time=time.monotonic()+30
            except Exception as e:
                res.result_code=(2 if isinstance(e,InterruptedError) else 1 if isinstance(e,PermissionError)
                                 else 3 if isinstance(e,(ConnectionError,TimeoutError)) else 4 if isinstance(e,io.SessionError)
                                 else 5 if isinstance(e,ValueError) else 7 if k==ApproachObject else 6)
                res.message=str(e)[:200] or type(e).__name__
                print("failed",res.message,flush=True)
                if res.result_code!=5 or not skills.holding: skills.finish()
            finally:
                skills.goal=None
                done.set()
    except (KeyboardInterrupt,ExternalShutdownException): pass
    except RCLError:
        if rclpy.ok(): raise
    finally:
        pool.shutdown()
        thread.join(timeout=2)
        for server in servers: server.destroy()
        api.destroy_node()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=="__main__":
    main()
