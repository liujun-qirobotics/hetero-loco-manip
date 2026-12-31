#include "walk_level.hpp"
#include "robot_control.hpp"
#include "mpc_control.hpp"
#include "coordinator.hpp"
#include "paper_kinematics.hpp"
#include "viewer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <legged_wbc_interfaces/msg/manual_command.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include <legged_wbc_interfaces/msg/joint_command.hpp>
#include <legged_wbc_interfaces/msg/skill_interruption.hpp>
#include <legged_wbc_interfaces/srv/skill_session.hpp>
#include <whole_body_interfaces/msg/control_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <thread>
#include <set>

namespace wbc=legged_wbc_interfaces::msg;
using Session=legged_wbc_interfaces::srv::SkillSession;
using Stop=std_srvs::srv::SetBool;
using Status=whole_body_interfaces::msg::ControlState;
using Clock=std::chrono::steady_clock;
double seconds() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }

void run(const std::string& root) {
  auto node=std::make_shared<rclcpp::Node>("whole_body_sim");
  Coordinator gate;
  Handoff control;
  auto states=node->create_publisher<wbc::RobotState>("wbc/robot_state",1);
  auto commands=node->create_publisher<wbc::JointCommand>("wbc/joint_command",1);
  auto status=node->create_publisher<Status>("wbc/control_state",1);
  auto pose=node->create_publisher<geometry_msgs::msg::PoseStamped>("sim/base_pose",1);
  auto tcp_pose=node->create_publisher<geometry_msgs::msg::PoseStamped>("sim/tcp_pose",1);
  auto interrupts=node->create_publisher<wbc::SkillInterruption>("wbc/skill_interruption",rclcpp::QoS(10).reliable().transient_local());
  auto notify=[&](const std::string& id,uint8_t reason){
    if(id.empty()) return;
    wbc::SkillInterruption msg;
    msg.header.stamp=node->now();
    msg.session_id=id;
    msg.reason=reason;
    interrupts->publish(msg);
  };
  auto nav=node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",1,
    [&](const geometry_msgs::msg::Twist& v){
      Motion cmd;
      cmd.mode=Motion::WALK;
      cmd.base_velocity={v.linear.x,v.linear.y,v.angular.z};
      gate.input("navigation",cmd,seconds());
    });
  auto manual=node->create_subscription<wbc::ManualCommand>("wbc/input/manual",1,
    [&](const wbc::ManualCommand& v){
      Motion cmd;
      cmd.mode=v.active?Motion::WALK:0;
      std::copy_n(v.base_velocity.begin(),3,cmd.base_velocity.begin());
      auto id=gate.session;
      gate.input("manual",cmd,seconds());
      if(gate.session.empty()) notify(id,wbc::SkillInterruption::MANUAL_TAKEOVER);
    });
  auto session=node->create_service<Session>("wbc/skill_session",
    [&](Session::Request::SharedPtr req,Session::Response::SharedPtr res){
      if(req->operation==Session::Request::START) res->accepted=gate.start(seconds());
      if(req->operation==Session::Request::END) res->accepted=gate.cancel(req->session_id);
      if(res->accepted) res->session_id=req->operation==Session::Request::START?gate.session:req->session_id;
      else res->reason="busy, stopped or invalid session";
    });
  auto stop=node->create_service<Stop>("wbc/stop",
    [&](Stop::Request::SharedPtr req,Stop::Response::SharedPtr res){
      notify(gate.session,wbc::SkillInterruption::WBC_INACTIVE);
      gate.stop(req->data);
      res->success=true;
      res->message=gate.reason;
    });
  const bool grasp=node->declare_parameter("grasp",false);
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML((root+(grasp?"/model/grasp.xml":"/model/flat.xml")).c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  auto m=model.get();
  if(!m) throw std::runtime_error(error);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
  auto d=data.get();
  std::unique_ptr<Viewer> viewer;
  if(node->declare_parameter("viewer",false)) viewer=std::make_unique<Viewer>(m);
  Policy policy(root+"/policy");
  // Match the Deploy bridge until the first motion request.
  const Frame stand{0,.67,-1.3,0,.67,-1.3,0,.67,-1.3,0,.67,-1.3};
  Frame target=stand,landing=stand;
  double activated=-1;
  paper_model::Kinematics kin(m);
  const bool leveling=node->declare_parameter("walk_level",true);
  WalkLevel level;
  auto params=whole_body::Parameters::load(root+"/config/paper_nominal.yaml");
  if(leveling) params.walk.pitch=0;
  whole_body::Controller mpc(kin,params);
  bool close=false;
  auto skill=node->create_subscription<Motion>("wbc/input/motion",1,[&](const Motion& cmd){
    auto id=gate.session;
    if(gate.input("skill",cmd,seconds())) mpc.clear();
    if(gate.session.empty()) notify(id,wbc::SkillInterruption::WBC_INACTIVE);
  });
  auto goals=node->create_subscription<whole_body::Goal>("wbc/input/mpc_goal",1,[&](const whole_body::Goal& g){
    auto id=gate.session;
    if(mpc.accept(g,gate,seconds())) close=g.close_gripper && g.mode==whole_body::Goal::STANCE;
    if(gate.session.empty()) notify(id,wbc::SkillInterruption::WBC_INACTIVE);
  });
  Motion u;
  paper_model::State x;
  std::vector<Joint> joints;
  std::array<int,4> feet;
  for(int i=0;i<4;++i) {
    feet[i]=lookup(m,mjOBJ_GEOM,legs[i]);
    for(auto part:{"hip","thigh","calf"}) joints.push_back(joint(m,std::string(legs[i])+"_"+part));
  }
  const auto leg_joints=joints;
  Status feedback;
  feedback.arm_target.fill(0.);
  for(int i=0;i<12;++i) d->qpos[joints[i].q]=target[i];
  for(int i=0;i<6;++i) {
    joints.push_back(joint(m,"link"+std::to_string(i+1)));
    d->qpos[joints.back().q]=feedback.arm_target[i];
  }
  const int base=lookup(m,mjOBJ_BODY,"base_link"), ground=lookup(m,mjOBJ_GEOM,"ground");
  const int payload=grasp?lookup(m,mjOBJ_GEOM,"payload_box"):-1;
  const int pads[]={lookup(m,mjOBJ_BODY,"link7"),lookup(m,mjOBJ_BODY,"link8")};
  const Joint fingers[]={joint(m,"finger1"),joint(m,"finger2")};
  const int tcp=lookup(m,mjOBJ_SITE,"grasp_tcp");
  constexpr int canonical[]{3,4,5,0,1,2,9,10,11,6,7,8,12,13,14,15,16,17};
  wbc::RobotState state;
  wbc::JointCommand cmd;
  for(int i=0;i<18;++i)
    cmd.joint_names[i]=state.joint_names[i]=mj_id2name(m,mjOBJ_JOINT,joints[canonical[i]].id);
  std::array<Vec,4> anchors;
  Vec origin;
  Mat initial;
  double initial_pitch=0,integral=0,anchored_at=0;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const double dt=m->opt.timestep;
  auto wake=Clock::now();
  bool reset=false;
  for(int tick=0;rclcpp::ok();++tick) {
    const double t=d->time;
    mj_forward(m,d);
    const Mat rot=Eigen::Map<Mat>(d->xmat+9*base);
    const Vec pos=Eigen::Map<Vec>(d->xpos+3*base);
    const double pitch=std::asin(std::clamp(-rot(2,0),-1.,1.));
    feedback.payload_present=grasp;
    if(grasp) std::copy_n(d->geom_xpos+3*payload,3,feedback.payload_xyz.begin());
    bool touch[2]={};
    feedback.grounded=false;
    std::set<int> touching;
    for(int i=0;i<d->ncon;++i) {
      int a=d->contact[i].geom1,b=d->contact[i].geom2;
      if(grasp && (a==payload || b==payload)) {
        const int other=a==payload?b:a;
        feedback.grounded|=other==ground;
        for(int k=0;k<2;++k) touch[k]|=m->geom_bodyid[other]==pads[k];
        continue;
      }
      if(a!=ground && b!=ground) continue;
      int g=a==ground?b:a;
      if(std::find(feet.begin(),feet.end(),g)==feet.end())
        throw std::runtime_error("Unexpected ground contact");
      touching.insert(g);
    }
    feedback.bilateral=touch[0] && touch[1];
    if(!pos.allFinite() || !rot.allFinite() || pos.z()<.16 || std::abs(pitch)>.8)
      throw std::runtime_error("Invalid base feedback");
    feedback.linear_speed=Eigen::Map<Vec>(d->qvel).norm();
    feedback.angular_speed=Eigen::Map<Vec>(d->qvel+3).norm();
    if(tick%10==0) {
      auto id=gate.session;
      gate.expire(seconds());
      if(gate.session.empty()) notify(id,wbc::SkillInterruption::WBC_INACTIVE);
      executor.spin_some();
      x.head<6>()<<pos,std::atan2(rot(1,0),rot(0,0)),pitch,std::atan2(rot(2,1),rot(2,2));
      for(int i=0;i<6;++i) x[6+i]=d->qpos[joints[12+i].q];
      try {
        u=mpc.update(gate,control,x,activated>=0 && t-activated>=.5,feedback);
        gate.expire(seconds());
        if(gate.session.empty() && feedback.mpc_active) {
          notify(u.session_id,wbc::SkillInterruption::WBC_INACTIVE);
          u=gate.command();
          feedback.mpc_active=false;
          mpc.clear();
        }
      } catch(const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(),"MPC aborted: %s",error.what());
        notify(gate.session,wbc::SkillInterruption::WBC_INACTIVE);
        gate.cancel(gate.session);
        gate.reason="mpc_failure";
        mpc.clear();
        u=gate.command();
      }
    }
    auto previous=control.mode;
    if(activated<0 && t>=1. && u.mode!=0) {
      activated=t;
      reset=true;
    }
    const double blend=activated<0?0.:ramp((t-activated)/.5);
    if(blend==1.) control.step(u,t,dt,pitch,feedback.linear_speed<.09 && feedback.angular_speed<.25,touching.size());
    if(previous!=control.mode) {
      if(control.mode=="landing"){
        landing=target;
        for(int i=0;i<12;i++)landing[i]+=level.offset(i);
        level={};
      }
      if(control.mode=="stance") {
        anchored_at=t;
        initial_pitch=pitch;
        origin=pos;
        initial=rot;
        integral=0;
        for(int i=0;i<4;++i) anchors[i]=Eigen::Map<Vec>(d->geom_xpos+3*feet[i]);
      }
      if(control.mode=="release") {
        policy.reset();
        reset=true;
      }
    }
    if(!control.ready() && t-control.since>6.) throw std::runtime_error("Handoff timeout: "+control.mode);
    const auto& v=control.velocity;
    if(leveling && blend==1. && (control.mode=="walk" || control.mode=="brake")) level.update(pitch,dt);
    if(control.anchored() && t-anchored_at>=.2) level={};
    if(control.mode=="landing") {
      double w=ramp(t-control.since);
      for(int i=0;i<12;++i) target[i]=(1-w)*landing[i]+w*policy.home[i];
    } else if(activated>=0 && (tick%10==0 || reset) && (!control.anchored() || control.mode=="release")) {
      target=policy.step(d,leg_joints,rot,v[0],v[1],v[2]);
      reset=false;
    }
    for(int i=0;i<12;++i) {
      auto j=joints[i];
      double hold=(i%3==2?75.:60.)*(stand[i]-d->qpos[j.q])-5*d->qvel[j.v];
      double walk=policy.kp[i]*(target[i]+level.offset(i)-d->qpos[j.q])-policy.kd[i]*d->qvel[j.v];
      d->ctrl[j.actuator]=(1-blend)*hold+blend*walk;
    }
    if(control.anchored()) {
      integral=std::clamp(integral+(control.pitch_ref-pitch)*dt,-.12,.12);
      Mat desired=initial*Eigen::AngleAxisd(control.pitch_ref-initial_pitch+integral,Vec::UnitY()).toRotationMatrix();
      double age=t-control.since;
      double weight=control.mode=="release"?1-ramp(age/.4):ramp((t-anchored_at)/.2);
      support(m,d,base,feet,joints,anchors,origin,pos,rot,desired,weight);
    }
    for(int i=0;i<6;++i) {
      auto j=joints[12+i];
      double& q=feedback.arm_target[i];
      if(control.ready() && blend==1.) {
        // Deploy starts joints 2 and 3 at a limit. Never jump into the margin.
        const double lo=std::min(q,m->jnt_range[2*j.id]+.03);
        const double hi=std::max(q,m->jnt_range[2*j.id+1]-.03);
        q=std::clamp(q+dt*u.arm_velocity[i],lo,hi);
      }
      d->ctrl[j.actuator]=d->qfrc_bias[j.v]+55*(q-d->qpos[j.q])-4*d->qvel[j.v];
    }
    if(grasp && control.anchored()) {
      bool grip=close && feedback.mpc_active && control.mode=="stance" && !gate.session.empty();
      for(int i=0;i<2;++i) {
        auto j=fingers[i];
        double goal=(i?-1:1)*(grip?-.005:.041);
        d->ctrl[j.actuator]=std::clamp(450*(goal-d->qpos[j.q])-4*d->qvel[j.v],-5.,5.);
      }
    } else for(auto j:fingers) d->ctrl[j.actuator]=0;
    // Only this loop commits bounded torques. The ROS message mirrors that tick.
    for(int i=0;i<18;++i) {
      auto j=joints[canonical[i]];
      double& tau=d->ctrl[j.actuator];
      if(!std::isfinite(tau)) throw std::runtime_error("Nonfinite torque");
      tau=std::clamp(tau,m->actuator_ctrlrange[2*j.actuator],m->actuator_ctrlrange[2*j.actuator+1]);
      if(!std::isfinite(d->qpos[j.q]) || !std::isfinite(d->qvel[j.v]) ||
         !std::isfinite(d->qfrc_actuator[j.v])) throw std::runtime_error("Invalid joint feedback");
      state.position[i]=d->qpos[j.q];
      state.velocity[i]=d->qvel[j.v];
      state.effort[i]=d->qfrc_actuator[j.v];
      cmd.position[i]=state.position[i];
      cmd.effort_ff[i]=tau;
    }
    if(tick%10==0) {
      state.header.stamp=node->now();
      cmd.header=feedback.header=state.header;
      state.leg_valid=state.arm_valid=state.imu_valid=true;
      std::copy_n(d->xquat+4*base,4,state.base_quat_wxyz.begin());
      std::copy_n(d->qvel+3,3,state.base_angular_velocity.begin());
      feedback.mode=t<1.?"warmup":activated<0?"hold":blend<1.?"activate":control.mode;
      feedback.owner=gate.owner;
      feedback.reason=gate.reason;
      feedback.base_velocity=v;
      feedback.pitch=pitch;
      feedback.pitch_target=control.pitch_ref;
      feedback.support_count=touching.size();
      geometry_msgs::msg::PoseStamped p;
      p.header=state.header;
      p.header.frame_id="world";
      p.pose.position.x=pos.x(); p.pose.position.y=pos.y(); p.pose.position.z=pos.z();
      auto& q=p.pose.orientation;
      q.w=state.base_quat_wxyz[0]; q.x=state.base_quat_wxyz[1];
      q.y=state.base_quat_wxyz[2]; q.z=state.base_quat_wxyz[3];
      pose->publish(p);
      const auto tip=kin.evaluate(x);
      const Eigen::Quaterniond orientation(tip.linear());
      p.pose.position.x=tip.translation().x();
      p.pose.position.y=tip.translation().y();
      p.pose.position.z=tip.translation().z();
      q.w=orientation.w(); q.x=orientation.x(); q.y=orientation.y(); q.z=orientation.z();
      tcp_pose->publish(p);
      states->publish(state);
      commands->publish(cmd);
      status->publish(feedback);
      if(viewer && !viewer->render(m,d,nullptr,d->site_xpos+3*tcp)) break;
    }
    mj_step(m,d);
    wake+=std::chrono::milliseconds(2);
    if(Clock::now()-wake>std::chrono::milliseconds(20)) wake=Clock::now();
    std::this_thread::sleep_until(wake);
  }
}

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {
    if(argc<2) throw std::runtime_error("Expected package share directory");
    run(argv[1]);
  } catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
