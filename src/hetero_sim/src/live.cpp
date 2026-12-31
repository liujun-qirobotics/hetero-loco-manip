#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include "gripper.hpp"
#include "navigation.hpp"
#include "locomotion.hpp"
#include "manual_arm.hpp"
#include <legged_wbc_interfaces/msg/wbc_status.hpp>
#include <legged_wbc_interfaces/srv/set_mode.hpp>
#include "robot_control.hpp"
#include "mpc_control.hpp"
#include "guide_handoff.hpp"
#include "paper_kinematics.hpp"
#include "viewer.hpp"
#include "wrist.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <legged_wbc_interfaces/msg/manual_command.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include <legged_wbc_interfaces/msg/joint_command.hpp>
#include <legged_wbc_interfaces/msg/skill_interruption.hpp>
#include <legged_wbc_interfaces/srv/skill_session.hpp>
#include <whole_body_interfaces/msg/control_state.hpp>
#include <whole_body_interfaces/msg/guide_balance.hpp>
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
  const bool leveling=node->declare_parameter("walk_level",false);
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only=true;
  const auto name=node->declare_parameter<std::string>("controller","rl",startup);
  auto backend=locomotion::create(name,root+"/policy",leveling);
  const bool isGuide=backend->balance()!=nullptr;
  Coordinator gate(isGuide);
  const bool balance_enabled=node->declare_parameter("guide_balance",true,startup);
  using BalanceMsg=whole_body_interfaces::msg::GuideBalance;
  rclcpp::Publisher<BalanceMsg>::SharedPtr balance_pub;
  if(isGuide) balance_pub=node->create_publisher<BalanceMsg>("wbc/guide_balance",1);
  const bool teleop_only=node->declare_parameter("teleop_only",false);
  const bool guideUpper=isGuide && !teleop_only;
  if(guideUpper && !balance_enabled)
    throw std::invalid_argument("Guide navigation and skills require guide_balance");
  RCLCPP_INFO(node->get_logger(),"Leg backend: %s%s",name.c_str(),isGuide?(balance_enabled?(guideUpper?" (navigation + skills)":" (LB+Y balance and trot)"):" (fixed stand only)"):"");
  bool holding=false,preparing=false,armed=false;
  using Mode=legged_wbc_interfaces::srv::SetMode;
  auto status_pub=node->create_publisher<wbc::WbcStatus>("wbc/status",1);
  wbc::WbcStatus pad_status;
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
      if(teleop_only || preparing || holding) return;
      cmd.mode=Motion::WALK;
      cmd.base_velocity={v.linear.x,v.linear.y,v.angular.z};
      gate.input("navigation",cmd,seconds());
    });
  auto session=node->create_service<Session>("wbc/skill_session",
    [&](Session::Request::SharedPtr req,Session::Response::SharedPtr res){
      if(teleop_only || holding || preparing) {res->reason="manual mode";return;}
      if(req->operation==Session::Request::START) res->accepted=gate.start(seconds());
      if(req->operation==Session::Request::END) res->accepted=gate.cancel(req->session_id);
      if(res->accepted) res->session_id=req->operation==Session::Request::START?gate.session:req->session_id;
      else res->reason="busy, stopped or invalid session";
    });
  auto stop=node->create_service<Stop>("wbc/stop",
    [&](Stop::Request::SharedPtr req,Stop::Response::SharedPtr res){
      notify(gate.session,wbc::SkillInterruption::WBC_INACTIVE);
      if(req->data) preparing=armed=false;
      gate.stop(req->data);
      res->success=true;
      res->message=gate.reason;
    });
  const bool grasp=node->declare_parameter("grasp",false);
  const bool blue=grasp && node->declare_parameter("blue_target",false);
  const bool home=blue && node->declare_parameter("residential",false);
  const bool objects=home && node->declare_parameter("deploy_objects",false);
  Gripper gripper;
  gripper.speed=node->declare_parameter("gripper_speed",gripper.speed);
  gripper.kp=node->declare_parameter("gripper_kp",gripper.kp);
  gripper.kd=node->declare_parameter("gripper_kd",gripper.kd);
  if(!(gripper.speed>0 && gripper.kp>0 && gripper.kd>=0) ||
     !std::isfinite(gripper.speed+gripper.kp+gripper.kd))
    throw std::invalid_argument("Invalid gripper speed or gains");
  const double grip_limit=node->declare_parameter("grip_limit",5.);
  if(!(grip_limit>=0 && grip_limit<=5)) throw std::invalid_argument("Invalid gripper force limit");
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML((root+(objects?"/model/home_tasks.xml":home?"/model/transport.xml":blue?"/model/vision.xml":grasp?"/model/grasp.xml":"/model/flat.xml")).c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  auto m=model.get();
  if(!m) throw std::runtime_error(error);
  if(blue && !home) m->geom_matid[lookup(m,mjOBJ_GEOM,"ground")]=lookup(m,mjOBJ_MATERIAL,"neutral_floor");
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
  auto d=data.get();
  std::unique_ptr<Viewer> viewer;
  if(node->declare_parameter("viewer",false)) viewer=std::make_unique<Viewer>(
      m,node->declare_parameter<std::string>("viewport.mode","chase"),
      node->declare_parameter("viewport.distance",2.8),
      node->declare_parameter("viewport.elevation",-24.));
  std::unique_ptr<Wrist> wrist;
  if(node->declare_parameter("wrist",false))wrist=std::make_unique<Wrist>(*node,m);
  double activated=-1;
  paper_model::Kinematics kin(m);
  auto params=whole_body::Parameters::load(root+"/config/paper_nominal.yaml");
  if(isGuide) {
    params.useGuide();
    params.reachWeight=node->declare_parameter("walk_reach_weight",0.,startup);
    if(!std::isfinite(params.reachWeight) || params.reachWeight<0)
      throw std::invalid_argument("Invalid walk_reach_weight");
  }
  if(leveling) params.walk.pitch=0;
  whole_body::Controller mpc(kin,params);
  bool close=false,guidedReach=false;
  auto skill=node->create_subscription<Motion>("wbc/input/motion",1,[&](const Motion& cmd){
    auto id=gate.session;
    if(gate.input("skill",cmd,seconds())) mpc.clear();
    if(gate.session.empty()) notify(id,wbc::SkillInterruption::WBC_INACTIVE);
  });
  auto goals=node->create_subscription<whole_body::Goal>("wbc/input/mpc_goal",1,[&](const whole_body::Goal& g){
    auto id=gate.session;
    if(mpc.accept(g,gate,seconds())) {
      close=g.close_gripper && g.mode==whole_body::Goal::STANCE;
      guidedReach=g.guided && !close && g.mode==whole_body::Goal::STANCE;
    }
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
  double prepare_time=0.;
  std::array<double,6> start_arm{};
  auto set_mode=node->create_service<Mode>("wbc/set_mode",
    [&](Mode::Request::SharedPtr req,Mode::Response::SharedPtr res){
      res->request_id=++pad_status.last_request_id;
      const bool enable=req->mode==Mode::Request::WBC;
      if(gate.stopped || (!enable && req->mode!=Mode::Request::HOLD && req->mode!=Mode::Request::STAND)) {
        pad_status.last_request_accepted=false;
        res->reason="stopped or unsupported mode";
        return;
      }
      notify(gate.session,wbc::SkillInterruption::MANUAL_TAKEOVER);
      Motion stop;
      stop.mode=Motion::WALK;
      gate.input("manual",stop,seconds());
      mpc.clear();
      holding=!enable;
      armed=false;
      preparing=enable;
      start_arm=feedback.arm_target;
      prepare_time=0.;
      res->queued=pad_status.last_request_accepted=true;
      res->reason=enable?"prepare WBC":"stand and hold";
    });
  int pitch_key=2;
  double pitch_deadline=0;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr pitch_input;
  if(isGuide && balance_enabled)
    pitch_input=node->create_subscription<std_msgs::msg::Int8>("wbc/input/guide_pitch_key",1,
      [&](const std_msgs::msg::Int8& key) {
        if((!armed && !guideUpper) || holding || preparing || gate.stopped) return;
        // Latch a tap on level until the next up/down command.
        if(key.data!=0 || pitch_key!=2) pitch_key=key.data;
        pitch_deadline=seconds()+.30;
      });
  auto manual=node->create_subscription<wbc::ManualCommand>("wbc/input/manual",1,
    [&](const wbc::ManualCommand& v){
      if(gate.stopped || holding || preparing || (teleop_only && !armed)) return;
      Motion cmd;
      cmd.mode=v.active?Motion::WALK:0;
      if(v.active) std::copy_n(v.base_velocity.begin(),3,cmd.base_velocity.begin());
      if(v.active) manualArm(kin,feedback.arm_target,v,cmd);
      auto id=gate.session;
      if(gate.input("manual",cmd,seconds())) {
        mpc.clear();
        notify(id,wbc::SkillInterruption::MANUAL_TAKEOVER);
        if(v.gripper) gripper.closed=v.gripper<0;
      }
    });
  for(int i=0;i<12;++i) d->qpos[joints[i].q]=locomotion::stand[i];
  for(int i=0;i<6;++i) {
    joints.push_back(joint(m,"link"+std::to_string(i+1)));
    d->qpos[joints.back().q]=feedback.arm_target[i];
  }
  const int base=lookup(m,mjOBJ_BODY,"base_link"), ground=lookup(m,mjOBJ_GEOM,home?"floor":"ground");
  if(home) {
    d->qpos[0]=-.55;
    m->geom_group[ground]=0;
    m->geom_friction[3*ground]=1.;
    m->geom_friction[3*ground+1]=.005;
    m->geom_friction[3*ground+2]=.0001;
  }
  const int payload=grasp && !objects?lookup(m,mjOBJ_GEOM,"payload_box"):-1;
  const int apple=objects?lookup(m,mjOBJ_BODY,"Apple_01"):-1;
  const int banana=objects?lookup(m,mjOBJ_BODY,"Banana_01"):-1;
  const int can=objects?lookup(m,mjOBJ_BODY,"Can_01"):-1;
  int selected=apple;
  std::string selectedName=objects?"Apple_01":"";
  // Selection only changes measurement routing. Never move or attach a body.
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr selection;
  if(objects) selection=node->create_subscription<std_msgs::msg::String>(
    "sim/payload_target",1,[&](std_msgs::msg::String::ConstSharedPtr msg){
      if(msg->data=="Apple_01") selected=apple;
      else if(msg->data=="Banana_01") selected=banana;
      else if(msg->data=="Can_01") selected=can;
      else return;
      selectedName=msg->data;
    });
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
  std::unique_ptr<Navigation> navigation;
  if(node->declare_parameter("navigation.enabled",false)) {
    if(!home || m->jnt_type[0]!=mjJNT_FREE) throw std::runtime_error("Navigation requires the residential floating base");
    m->geom_group[ground]=5;  // Include the floor in Livox ray casts.
    navigation=std::make_unique<Navigation>(*node,dt);
  }
  auto wake=Clock::now();
  // Fault the controller, not the simulation process. Hold the measured arm
  // pose while Guide returns to level. A reset requires an explicit stop service call.
  auto groundFault=[&](int geom,double gap) {
    if(gate.stopped) return;
    const char* name=mj_id2name(m,mjOBJ_GEOM,geom);
    const char* body=mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[geom]);
    RCLCPP_ERROR(node->get_logger(),
      "Ground protection: body=%s geom=%s id=%d clearance=%.5f tcp_z=%.5f payload=%s t=%.3f",
      body?body:"unnamed",name?name:"unnamed",geom,gap,d->site_xpos[3*tcp+2],selectedName.c_str(),d->time);
    notify(gate.session,wbc::SkillInterruption::WBC_INACTIVE);
    gate.stop(true);
    gate.reason="ground_contact";
    mpc.clear();
    u=Motion{};
    preparing=armed=false;
    feedback.mpc_active=false;
    for(int i=0;i<6;++i) feedback.arm_target[i]=d->qpos[joints[12+i].q];
  };
  const int fingerGeoms[]={lookup(m,mjOBJ_GEOM,"finger1_mesh"),lookup(m,mjOBJ_GEOM,"finger2_mesh")};
  for(int tick=0;rclcpp::ok();++tick) {
    const double t=d->time;
    mj_forward(m,d);
    const Mat rot=Eigen::Map<Mat>(d->xmat+9*base);
    const Vec pos=Eigen::Map<Vec>(d->xpos+3*base);
    const double pitch=std::asin(std::clamp(-rot(2,0),-1.,1.));
    feedback.payload_present=grasp;
    feedback.payload_id=selectedName;
    if(objects) std::copy_n(d->xpos+3*selected,3,feedback.payload_xyz.begin());
    else if(grasp) std::copy_n(d->geom_xpos+3*payload,3,feedback.payload_xyz.begin());
    bool touch[2]={};
    feedback.grounded=false;
    guide::Support supportState{m,base,feet};
    std::set<int> touching;
    for(int i=0;i<d->ncon;++i) {
      int a=d->contact[i].geom1,b=d->contact[i].geom2;
      const bool first=objects?m->geom_bodyid[a]==selected:a==payload;
      const bool second=objects?m->geom_bodyid[b]==selected:b==payload;
      if(grasp && (first || second)) {
        const int other=first?b:a;
        feedback.grounded|=other==ground;
        for(int k=0;k<2;++k) touch[k]|=m->geom_bodyid[other]==pads[k];
        continue;
      }
      if(a!=ground && b!=ground) continue;
      int g=a==ground?b:a;
      if(objects && (m->geom_bodyid[g]==apple || m->geom_bodyid[g]==banana || m->geom_bodyid[g]==can)) continue;
      if(std::find(feet.begin(),feet.end(),g)==feet.end()) {
        if(!objects) throw std::runtime_error("Unexpected ground contact");
        groundFault(g,d->contact[i].dist);
        continue;
      }
      if(isGuide && d->contact[i].efc_address>=0)
        supportState.contactIndex[std::find(feet.begin(),feet.end(),g)-feet.begin()]=i;
      touching.insert(g);
    }
    if(objects && !gate.stopped && control.mode=="stance" && d->site_xpos[3*tcp+2]<.06) {
      for(int geom:fingerGeoms) {
        const double gap=mj_geomDistance(m,d,geom,ground,.01,nullptr);
        if(gap<.002) groundFault(geom,gap);
      }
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
        const bool active=activated>=0 && t-activated>=.5 &&
          (!guideUpper || backend->balance()->blend>=1.);
        u=mpc.update(gate,control,x,active,feedback);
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
    // Only advance the arm after the previous physics tick completed the
    // balance ramp. Freeze the arm reference during a loss of support.
    const bool balanced=!isGuide || !balance_enabled || backend->balance()->blend>=1.;
    if(!gate.stopped && (preparing || holding)) {
      u=Motion{};
      if(holding && activated>=0) u.mode=Motion::STANCE;
      if(preparing) {
        u.mode=Motion::WALK;
        // Same working configuration as grasp_fixture.ready, reached before
        // enabling stick inputs. Start from the current reference on re-entry.
        constexpr double ready[]={0.,1.776,-.587,0.,-1.10,0.};
        if(activated>=0 && t-activated>=.5 && control.mode=="walk" && balanced) {
          prepare_time+=dt;
          const double a=ramp(prepare_time/2.6);
          double error=0;
          for(int i=0;i<6;++i) {
            double goal=start_arm[i]+a*(ready[i]-start_arm[i]);
            u.arm_velocity[i]=std::clamp(6*(goal-feedback.arm_target[i]),-1.35,1.35);
            error=std::max(error,std::abs(ready[i]-feedback.arm_target[i]));
          }
          if(prepare_time>3.2 && error<.01) {
            preparing=false;
            armed=true;
            RCLCPP_INFO(node->get_logger(),"WBC ready");
          }
        }
      }
    }
    auto previous=control.mode;
    if(activated<0 && t>=1. && u.mode!=0) {
      activated=t;
    }
    const double blend=activated<0?0.:ramp((t-activated)/.5);
    const bool manualPitch=isGuide && gate.owner=="manual" && !preparing && !holding &&
      !gate.stopped && seconds()<pitch_deadline && u.base_velocity==Speed{};
    if(guideUpper && !manualPitch) pitch_key=2;
    if(isGuide && !guideUpper && (!armed || seconds()>=pitch_deadline || u.base_velocity!=Speed{})) pitch_key=2;
    if(guideUpper && manualPitch && std::abs(pitch_key)<=1) {
      u.mode=Motion::STANCE;
      u.pitch_target=backend->balance()->pitch+pitch_key*dt*whole_body::slew[3];
    }
    const bool slow=feedback.linear_speed<.09 && feedback.angular_speed<.25;
    if(guideUpper && (gate.stopped || holding)) control=Handoff{};
    else if(blend==1.) {
      if(guideUpper) guideHandoff(control,*backend->balance(),u,t,dt,pitch,slow,touching.size());
      else if(!isGuide) control.step(u,t,dt,pitch,slow,touching.size());
    }
    if(!isGuide && previous!=control.mode && control.mode=="stance") {
        anchored_at=t;
        initial_pitch=pitch;
        origin=pos;
        initial=rot;
        integral=0;
        for(int i=0;i<4;++i) anchors[i]=Eigen::Map<Vec>(d->geom_xpos+3*feet[i]);
    }
    if(!control.ready() && t-control.since>6.) throw std::runtime_error("Handoff timeout: "+control.mode);
    auto v=control.velocity;
    supportState.coordinated=guideUpper;
    supportState.enabled=isGuide && balance_enabled && activated>=0 &&
      (guideUpper?!holding:(!gate.stopped && (preparing || armed)));
    if(guideUpper) {
      supportState.pitchTarget=control.pitch_ref;
    } else if(isGuide) {
      v={};
      if(armed && !gate.stopped && u.mode==Motion::WALK) v=u.base_velocity;
      if(supportState.enabled && armed && seconds()<pitch_deadline && std::abs(pitch_key)<=1)
        supportState.pitchTarget=backend->balance()->pitch+pitch_key*dt*whole_body::slew[3];
    }
    const auto torque=backend->step({d,leg_joints,rot,pitch,dt,tick,supportState},
      {v,!isGuide && control.mode=="landing",!isGuide && control.anchored(),!isGuide && control.mode=="release",
       ramp(t-control.since),activated<0?-1.:blend});
    for(int i=0;i<12;++i) d->ctrl[joints[i].actuator]=torque[i];
    if(isGuide) {
      const auto& applied=*backend->balance();
      v=applied.velocity;
      if(guideUpper) guideFeedback(control,applied);
    }
    if(!isGuide && control.anchored()) {
      integral=std::clamp(integral+(control.pitch_ref-pitch)*dt,-.12,.12);
      Mat desired=initial*Eigen::AngleAxisd(control.pitch_ref-initial_pitch+integral,Vec::UnitY()).toRotationMatrix();
      double age=t-control.since;
      double weight=control.mode=="release"?1-ramp(age/.4):ramp((t-anchored_at)/.2);
      support(m,d,base,feet,joints,anchors,origin,pos,rot,desired,weight);
    }
    for(int i=0;i<6;++i) {
      auto j=joints[12+i];
      double& q=feedback.arm_target[i];
      if(control.ready() && blend==1. && (!supportState.enabled || backend->balance()->blend>=1.)) {
        // Deploy starts joints 2 and 3 at a limit. Never jump into the margin.
        const double lo=std::min(q,m->jnt_range[2*j.id]+.03);
        const double hi=std::max(q,m->jnt_range[2*j.id+1]-.03);
        double rate=u.arm_velocity[i];
        if(objects && feedback.mpc_active && control.mode=="stance" && !gripper.closed &&
           selected==banana && guidedReach) {
          // During unloaded reach, bleed off accumulated servo tracking error.
          // Do not let a lagging arm build up a large position command.
          rate=std::clamp(rate-4.*(q-d->qpos[j.q]),-.75,.75);
        }
        q=std::clamp(q+dt*rate,lo,hi);
      }
      d->ctrl[j.actuator]=d->qfrc_bias[j.v]+55*(q-d->qpos[j.q])-4*d->qvel[j.v];
    }
    // Remember the last open/close request through idle and mode changes.
    if(feedback.mpc_active && control.mode=="stance" && !gate.session.empty())
      gripper.closed=close;
    if(grasp) gripper.step(m,d,fingers,grip_limit);
    else {
      // No payload in the flat tracking scene. Hold the two slides closed,
      // with bias compensation and the existing actuator force bounds.
      gripper.closed=true;
      gripper.step(m,d,fingers,grip_limit);
      for(const auto& j:fingers) {
        const auto* bounds=m->actuator_ctrlrange+2*j.actuator;
        auto& force=d->ctrl[j.actuator];
        force=std::clamp(force+d->qfrc_bias[j.v],std::max(-grip_limit,bounds[0]),
                         std::min(grip_limit,bounds[1]));
      }
    }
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
      if(isGuide && teleop_only && t>=1.) feedback.mode=backend->balance()->mode;
      if(guideUpper && t>=1. && activated>=0) {
        if(holding || gate.stopped) feedback.mode="hold";
        else if(backend->balance()->blend<1.) feedback.mode="activate";
      }
      pad_status.header=state.header;
      pad_status.feedback_fresh=true;
      pad_status.mode=gate.stopped?wbc::WbcStatus::FAULT:
        preparing?wbc::WbcStatus::TO_WBC:
        holding && !isGuide && activated>=0 && control.mode!="stance"?wbc::WbcStatus::BRAKING:
        holding || (!armed && (teleop_only || activated<0))?wbc::WbcStatus::HOLD:wbc::WbcStatus::WBC;
      pad_status.command_valid=pad_status.mode==wbc::WbcStatus::WBC;
      std::copy_n(v.begin(),3,pad_status.applied_base_velocity.begin());

      feedback.sim_time=t;
      feedback.owner=gate.owner;
      feedback.reason=gate.reason;
      feedback.base_velocity=v;
      feedback.pitch=pitch;
      feedback.pitch_target=isGuide?backend->balance()->pitch:control.pitch_ref;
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
      pad_status.applied_ee_pose={float(p.pose.position.x),float(p.pose.position.y),float(p.pose.position.z),
                                 float(q.w),float(q.x),float(q.y),float(q.z)};
      status_pub->publish(pad_status);
      states->publish(state);
      commands->publish(cmd);
      status->publish(feedback);
      if(balance_pub) {
        const auto& report=*backend->balance();
        BalanceMsg msg;
        msg.header=state.header;
        msg.header.frame_id="world";
        msg.mode=report.mode;
        msg.solved=report.solved;
        msg.mass=report.body.mass;
        msg.blend=report.blend;
        msg.pitch_target=report.pitch;
        msg.base_rpy={x[5],pitch,x[3]};
        for(int i=0;i<3;++i) {
          msg.com[i]=report.body.com[i];
          msg.base_xyz[i]=pos[i];
          for(int j=0;j<3;++j) msg.inertia_row_major[3*i+j]=report.body.inertia(i,j);
        }
        for(int i=0;i<4;++i) {
          msg.target_fz[i]=report.forces(2,i);
          const int id=supportState.contactIndex[i];
          if(id<0) continue;
          double f[6]{};
          mj_contactForce(m,d,id,f);
          const auto& contact=d->contact[id];
          const Vec force=Eigen::Map<const Mat>(contact.frame).transpose()*Eigen::Map<Vec>(f);
          msg.contact_fz[i]=contact.geom2==feet[i]?force.z():-force.z();
        }
        balance_pub->publish(msg);
        if(supportState.enabled && !report.solved)
          RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),1000,"Guide fallback: %s",report.mode);
      }
      if(wrist && tick%100==0)wrist->publish(m,d,state.header);
      if(viewer && !viewer->render(m,d,base,nullptr,d->site_xpos+3*tcp)) break;
    }
    if(navigation) navigation->sample(m,d,0);
    mj_step(m,d);
    wake+=std::chrono::milliseconds(2);
    const auto now=Clock::now();
    if(now-wake>std::chrono::milliseconds(20)) {
      if(navigation) navigation->skip(std::chrono::duration_cast<std::chrono::nanoseconds>(now-wake).count());
      wake=now;
    }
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
