#include "selection_path.hpp"
#include "viewer.hpp"
#include "paper_solver.hpp"
#include "response_trial.hpp"
#include "pick_task.hpp"
#include "nominal_mpc.hpp"
#include "residual_model.hpp"
#include <rosgraph_msgs/msg/clock.hpp>
#include <thread>
#include "go2_policy.hpp"
#include "transition_recorder.hpp"
#include "shadow_learner.hpp"
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <set>
#include <numeric>

using Vec = Eigen::Vector3d;
constexpr std::array<const char*,4> legs{"FL","FR","RL","RR"};

int lookup(mjModel* m, mjtObj type, const std::string& name) {
  int i = mj_name2id(m,type,name.c_str());
  if (i < 0) throw std::runtime_error("Missing model element " + name);
  return i;
}
Joint joint(mjModel* m,const std::string& actuator) {
  int a=lookup(m,mjOBJ_ACTUATOR,actuator), j=m->actuator_trnid[2*a];
  return {a,m->jnt_qposadr[j],m->jnt_dofadr[j],j};
}
double ramp(double t) {
  double s=std::clamp(t,0.,1.);
  return s*s*(3-2*s);
}

int run(const std::string& root,const std::string& experiment,const std::string& path,
        const std::shared_ptr<rclcpp::Node>& node) {
  if(!std::set<std::string>{"stance","walk","walk_extended","walk_arm","handoff","helix","disturbance","pick_three","calibrate","response","walk_stop"}.count(experiment))
    throw std::invalid_argument("Unknown experiment "+experiment);
  const bool cycling=experiment=="walk_stop";
  const bool measuring=experiment=="response" || cycling;
  const bool calibration=experiment=="calibrate";
  const bool picking=experiment=="pick_three";
  const bool disturbance=(experiment=="disturbance");
  const bool apply_disturbance=node->declare_parameter("apply_disturbance",true);
  const int force_axis=node->declare_parameter("force_axis",-1);
  if(force_axis < -1 || force_axis>2) throw std::invalid_argument("Invalid force axis");
  const bool capture=node->declare_parameter("capture_diagnostics",false);
  const bool helix=(experiment=="helix" || disturbance);
  const int laps=experiment=="helix"?node->declare_parameter("helix_laps",3):3;
  if(laps!=3 && laps!=6) throw std::invalid_argument("Expected 3 or 6 helix laps");
  const int end_tick=500+2500*laps;
  const bool visual=node->declare_parameter("viewer",false);
  const auto scene=node->declare_parameter<std::string>("scene",picking?"pick":((helix || visual)?"home":"flat"));
  if(scene!="home" && scene!="flat" && scene!="pick") throw std::runtime_error("Unknown scene "+scene);
  const double pitch_cmd=node->declare_parameter("pitch_rad",0.16);
  const double goal_z=node->declare_parameter("goal_height_m",0.10);
  const double goal_forward=node->declare_parameter("goal_forward_m",0.47);
  auto clock_pub=node->create_publisher<rosgraph_msgs::msg::Clock>("/clock",rclcpp::ClockQoS());
  auto tcp_pub=node->create_publisher<geometry_msgs::msg::PointStamped>("grasp_tcp",10);
  char error[1024]={};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
    mj_loadXML((root+"/model/"+scene+".xml").c_str(),nullptr,error,sizeof(error)),mj_deleteModel);
  auto m=model.get();
  if(!m) throw std::runtime_error(error);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
  auto d=data.get();
  const double mount=node->declare_parameter("mount_x_m",0.);
  if(!std::isfinite(mount) || std::abs(mount)>.15) throw std::runtime_error("mount_x_m outside +/-0.15 m");
  if(mount!=0) {
    m->body_pos[3*lookup(m,mjOBJ_BODY,"Piper")]+=mount;
    mj_setConst(m,d);
    mj_resetData(m,d);
  }
  std::unique_ptr<Viewer> viewer;
  if(visual) viewer=std::make_unique<Viewer>(m);
  const int wrist=picking?lookup(m,mjOBJ_BODY,"link6"):-1;
  std::unique_ptr<PickTask> pick_task;
  if(picking) pick_task=std::make_unique<PickTask>(m);
  Policy policy(root+"/policy");
  std::vector<Joint> joints,arm;
  std::array<int,4> feet;
  for(int k=0;k<4;++k) {
    feet[k]=lookup(m,mjOBJ_GEOM,legs[k]);
    for(auto segment:{"hip","thigh","calf"}) joints.push_back(joint(m,std::string(legs[k])+"_"+segment));
  }
  for(int i=1;i<=6;++i) arm.push_back(joint(m,"link"+std::to_string(i)));
  int tcp=lookup(m,mjOBJ_SITE,"grasp_tcp"), base=lookup(m,mjOBJ_BODY,"base_link"), ground=lookup(m,mjOBJ_GEOM,scene=="flat"?"ground":"floor");
  // Includes robot limbs, excludes every residential body (including hinged doors).
  std::vector<bool> robot_geom(m->ngeom,false);
  for(int g=0;g<m->ngeom;++g) {
    int b=m->geom_bodyid[g];
    while(b && b!=base) b=m->body_parentid[b];
    robot_geom[g]=(b==base);
  }
  Frame target=policy.home;
  Eigen::Matrix<double,6,1> folded;
  folded<<0,0.18,-0.6,0,0,0;
  // Start the three-metre run in the open central aisle, clear of the entry planter.
  if(helix) d->qpos[0]=1.5;
  if(helix || calibration) folded<<0,.70,-1.35,0,.35,0;
  if(experiment=="walk_extended" || (measuring && node->declare_parameter("extended",false))) folded<<0,0.65,-0.6,0,0,0;
  for(int i=0;i<12;++i) d->qpos[joints[i].q]=target[i];
  for(int i=0;i<6;++i) d->qpos[arm[i].q]=folded[i];
  mj_forward(m,d);
  std::ofstream csv(path);
  if(!csv) throw std::runtime_error("Cannot write "+path);
  auto load_response=[&]() {
    const auto cfg=YAML::LoadFile(root+"/config/paper_nominal.yaml");
    return paper_model::Response{cfg["height_m"].as<double>(),cfg["pitch_rad"].as<double>(),
      cfg["tau_height_s"].as<double>(),cfg["tau_pitch_s"].as<double>(),cfg["tau_roll_s"].as<double>()};
  };
  std::unique_ptr<paper_model::ResponseTrial> trial;
  if(measuring) {
    trial=std::make_unique<paper_model::ResponseTrial>(load_response(),m,
        node->declare_parameter("axis",0),node->declare_parameter("amplitude",.2),cycling);
    csv.precision(12);
  }
  if(!measuring) csv<<"time,mode,vx_cmd,x,y,z,vx,pitch,pitch_ref,feet,slip_m,tcp_x,tcp_y,tcp_z,ref_x,ref_y,ref_z,error,arm_margin_rad,nonfoot_ground_contacts,shoulder_ref,shoulder,vy_cmd,wz_cmd,mpc_us,residual_model,residual_norm,innovation_norm,outlier_probability,correction_mps,experiment,mount_x_m,fx,fy,fz,pick_index,pick_phase,object_x,object_y,object_z,bilateral,roll,mpc_backend,horizon_bound_violation,horizon_defect,shifted_warm_start\n";
  std::string mode="warmup";
  std::array<Vec,4> anchors;
  Vec origin=Vec::Zero(),tcp_start=Vec::Zero(),goal=Vec::Zero();
  Mat initial_rot=Mat::Identity();
  double stable=0,entry=0,stop_x=0,walk_start=0,goal_error=1,max_slip=0;
  bool reached=true;
  Frame landing_start;
  double landing_time=0, initial_pitch=0, pitch_integral=0;
  auto wall_start=std::chrono::steady_clock::now();
  std::vector<double> jac(3*m->nv);
  Eigen::Map<Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor>> J(jac.data(),3,m->nv);
  const std::string method=node->declare_parameter<std::string>("residual_model","nominal");
  const bool mixed=method=="mixed";
  const bool learned=mixed || method=="learned";
  paper_model::SafetyCost safety;
  if(mixed) {
    auto load_vector=[&](const char* key,auto& dst) {
      const auto values=node->declare_parameter<std::vector<double>>(key,
          std::vector<double>(dst.data(),dst.data()+dst.size()));
      if(values.size()!=size_t(dst.size())) throw std::invalid_argument(key);
      std::copy(values.begin(),values.end(),dst.data());
    };
    load_vector("safe_arm_pose",safety.pose);
    load_vector("safe_arm_weights",safety.arm);
    load_vector("safe_input_weights",safety.input);
  }
  ResidualModel learner(learned?"nominal":method);
  ResidualModel::Features previous_features;
  Vec previous_pos,previous_linear_command;
  Mat previous_heading;
  bool have_transition=false;
  Vec correction=Vec::Zero();
  const auto backend=node->declare_parameter<std::string>("mpc_backend","engineering");
  if(backend!="engineering" && backend!="ocs2") throw std::invalid_argument("Unknown MPC backend");
  const bool tune=node->declare_parameter("selection_path",false);
  if(tune && (backend!="ocs2" || experiment!="helix"))
    throw std::invalid_argument("Selection path requires OCS2 helix mode");
  const double delta_weight=node->declare_parameter("base_delta_weight",0.);
  if(delta_weight!=0 && backend!="ocs2") throw std::invalid_argument("Command delta requires OCS2");
  const double orientation_weight=node->declare_parameter("orientation_weight",0.);
  if(learned && backend!="ocs2") throw std::invalid_argument("learned requires OCS2");
  if(backend=="ocs2" && (!helix || (!learned && method!="nominal")))
    throw std::invalid_argument("OCS2 supports nominal, learned or mixed helix/disturbance");
  const int multiplier=node->declare_parameter("shadow_noise_factor",0);
  if(learned && !multiplier) throw std::invalid_argument("Set shadow_noise_factor and shadow_scales for learned MPC");
  paper_model::LearningDiagnostics diagnostics;
  double correction_speed=0;
  std::unique_ptr<paper_model::ShadowLearner> shadow;
  if(multiplier) {
    if(backend!="ocs2") throw std::invalid_argument("Shadow learning requires OCS2");
    shadow=std::make_unique<paper_model::ShadowLearner>(
        node->declare_parameter<std::string>("shadow_scales",""),multiplier,
        node->declare_parameter("rho_persistence",paper_model::default_rho_persistence),
        node->declare_parameter("uncertainty_beta",1.0));
  }
  const bool record=node->declare_parameter("record_transitions",false) || cycling || bool(shadow);
  if(record && !measuring && backend!="ocs2") throw std::invalid_argument("Recording requires OCS2 or response");
  std::optional<paper_model::TransitionRecorder> recorder;
  if(record && measuring) recorder.emplace(load_response());
  std::unique_ptr<paper_model::PaperSolver> paper_solver;
  double bound_error=0,shooting_defect=0;
  std::ofstream trace;
  if(mixed) {
    trace.open(path+".arm.csv");
    if(!trace) throw std::runtime_error("Cannot open joint diagnostics");
    trace.precision(15);
    trace<<"time,joint,q,dq,previous_command,rho\n";
  }
  bool shifted_warm_start=false;
  NominalMpc mpc;
  mpc.fixed_target=disturbance;
  std::array<int,3> recovery_streak{};
  std::array<double,3> recovered{-1,-1,-1};
  NominalMpc::State command=NominalMpc::State::Zero();
  double helix_start=0,yaw_start=0,solve_us=0;
  std::vector<std::vector<double>> circle_errors(laps-1);
  std::ofstream forecasts,candidates;
  if(node->declare_parameter("capture_candidates",false)) {
    if(!capture || !mixed || disturbance) throw std::invalid_argument("Candidates require mixed helix diagnostics");
    candidates.exceptions(std::ios::failbit|std::ios::badbit);
    candidates.open(path+".candidates.csv");
    candidates.precision(17);
    candidates<<"issue_tick,end_tick";
    for(int j=0;j<12;++j) candidates<<",x"<<j;
    for(int j=0;j<9;++j) candidates<<",u"<<j;
    candidates<<'\n';
  }
  if(capture && (!shadow || !helix)) throw std::invalid_argument("Diagnostics need a shadow learner");
  if(capture && mixed && !disturbance) {
    forecasts.exceptions(std::ios::failbit|std::ios::badbit);
    forecasts.open(path+".forecast.csv");
    forecasts.precision(17);
    forecasts<<"issue_tick,end_tick,m0,m1,m2,m3,m4,m5,eta,rho\n";
  }
  try {
  for(int tick=0;d->time<(picking?85:(laps==6?37:22)) && rclcpp::ok();++tick) {
    // mj_step leaves Cartesian transforms at the previous dynamics evaluation.
    if(helix || picking || calibration || measuring) mj_forward(m,d);
    double t=d->time;
    Vec force=Vec::Zero();
    if(calibration) {
      // Three small, separated perturbations of the frozen policy at zero command.
      auto* wrench=d->xfrc_applied+6*base;
      std::fill_n(wrench,6,0.);
      if(tick>=2500 && tick<2550) wrench[2]=-30;
      if(tick>=4500 && tick<4550) wrench[4]=6;
      if(tick>=6500 && tick<6550) wrench[3]=5;
      if(tick>=8500) return 0;
    }
    if(disturbance) {
      for(int axis=0;axis<3;++axis) {
        const int since=tick-(2000+axis*2000);
        if(apply_disturbance && (force_axis<0 || force_axis==axis) && since>=0 && since<250) force[axis]=100;
      }
      Eigen::Map<Vec>(d->xfrc_applied+6*base)=force;
    }
    Mat rot=Eigen::Map<Mat>(d->xmat+9*base);
    Vec pos=Eigen::Map<Vec>(d->xpos+3*base), tip=Eigen::Map<Vec>(d->site_xpos+3*tcp);
    double pitch=std::asin(std::clamp(-rot(2,0),-1.,1.));
    std::set<int> contact;
    int other_ground=0, furniture_contacts=0;
    for(int c=0;c<d->ncon;++c) {
      int a=d->contact[c].geom1,b=d->contact[c].geom2;
      if(robot_geom[a]!=robot_geom[b] && a!=ground && b!=ground) ++furniture_contacts;
      int other=(a==ground)?b:((b==ground)?a:-1);
      if(other>=0 && std::find(feet.begin(),feet.end(),other)==feet.end()) ++other_ground;
      if((helix || measuring) && (furniture_contacts || other_ground)) {
        for(int g:{a,b}) {
          const auto name=mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[g]);
          std::cerr<<"geom "<<g<<" body "<<(name?name:"unnamed")<<" ";
        }
        std::cerr<<(other_ground?"nonfoot-ground":"environment")<<"\n";
        break;
      }
      for(int f:feet) if((a==f && b==ground)||(a==ground && b==f)) contact.insert(f);
    }
    if((helix || measuring) && (furniture_contacts || other_ground)) throw std::runtime_error("Robot contacted furniture or grounded a non-foot geom at "+std::to_string(t));
    if(pos.z()<0.16 || !pos.allFinite() || std::abs(pitch)>0.8) throw std::runtime_error("Unstable base at "+std::to_string(t));
    double yaw=std::atan2(rot(1,0),rot(0,0));
    if(helix && mode=="warmup" && tick==500) {
      mode="helix"; helix_start=t; yaw_start=yaw; mpc.start=tip;
      for(int i=0;i<6;++i) mpc.posture[i]=d->qpos[arm[i].q];
      if(backend=="ocs2") {
        const auto response=load_response();
        if(record) recorder.emplace(response);
        paper_model::Pose initial=paper_model::Pose::Identity();
        initial.translation()=tip; initial.linear()=Eigen::Map<Mat>(d->site_xmat+9*tcp);
        paper_solver=std::make_unique<paper_model::PaperSolver>(paper_model::Kinematics(m),response,initial,disturbance,orientation_weight,safety,delta_weight,tune);
      }
    }
    if(measuring && tick==500) mode="response";
    if(!helix && mode=="warmup" && t>=1) {
      mode=calibration?"calibrate":(experiment=="stance"?"stop":"walk"); walk_start=pos.x();
    }
    double vx=0;
    if(mode=="helix") {
      if(tick%10==0) {
        const auto control_start=std::chrono::steady_clock::now();
        std::optional<paper_model::Observation> snapshot;
        paper_model::State state;
        paper_model::FrozenRollout frozen;
        if(paper_solver) {
          state.head<6>()<<pos,yaw,pitch,std::atan2(rot(2,1),rot(2,2));
          for(int j=0;j<6;++j) state[6+j]=d->qpos[arm[j].q];
          if(recorder && recorder->observe(tick,state) && shadow)
            diagnostics=shadow->update(tick,recorder->last_input(),recorder->last_label());
          snapshot=policy.preview(d,joints,rot);
          if(shadow && snapshot) frozen=shadow->freeze(tick,t-helix_start,state,*snapshot);
        }
        auto begin=std::chrono::steady_clock::now();
        if(paper_solver) {
          // The first policy call has no independent observation history.
          if(learned && !frozen && tick!=500) throw std::runtime_error("Missing learned MPC snapshot");
          const auto prediction=learned && frozen ? (mixed?paper_model::PredictionMode::Mixed:paper_model::PredictionMode::Learned)
                                                  : paper_model::PredictionMode::Nominal;
          if(mixed && frozen) for(int j=0;j<6;++j)
            trace<<t<<','<<j+1<<','<<state[6+j]<<','<<d->qvel[arm[j].v]<<','<<command[j+3]<<','<<frozen->rho<<'\n';
          paper_model::SolverResult solution;
          try { solution=paper_solver->solve(t-helix_start,state,frozen,prediction,command.head<3>()); }
          catch(const std::exception&) {
            if(mixed && recorder) recorder->save(path+".partial.csv");
            throw;
          }
          if(learned) correction_speed=solution.rollout.first_correction_mps*(mixed && frozen?1.-frozen->rho:1.);
          if(frozen) shadow->record_rollout(tick,solution.rollout);
          if(frozen && forecasts.is_open() && tick<end_tick) {
            const auto& stats=solution.rollout;
            for(int i=0;i<50;++i) {
              if(candidates.is_open()) {
                candidates<<tick<<','<<tick+10*(i+1);
                for(double value:stats.candidates.col(i)) candidates<<','<<value;
                candidates<<'\n';
              }
              forecasts<<tick<<','<<tick+10*(i+1);
              for(int j=0;j<6;++j) forecasts<<','<<stats.means(j,i);
              forecasts<<','<<stats.gates[i].eta<<','<<stats.probabilities[i]<<'\n';
            }
          }
          command=solution.command;
          bound_error=solution.max_bound_violation;
          shooting_defect=solution.max_shooting_defect;
          shifted_warm_start=solution.shifted_warm_start;
        } else {
          mj_jacSite(m,d,jac.data(),nullptr,tcp);
          NominalMpc::Jacobian H;
          H.col(0)=Vec(std::cos(yaw),std::sin(yaw),0);
          H.col(1)=Vec(-std::sin(yaw),std::cos(yaw),0);
          H.col(2)=Vec::UnitZ().cross(tip-pos);
          NominalMpc::Arm angles;
          for(int i=0;i<6;++i) {
            H.col(3+i)=J.col(arm[i].v);
            angles[i]=d->qpos[arm[i].q];
          }
          Vec drift_velocity=J*Eigen::Map<Eigen::VectorXd>(d->qvel,m->nv)-H*command;
          const Mat heading=Eigen::AngleAxisd(yaw,Vec::UnitZ()).toRotationMatrix();
          if(have_transition) {
            Vec velocity=previous_heading.transpose()*(pos-previous_pos)/NominalMpc::dt;
            learner.update(previous_features,velocity-previous_linear_command);
          }
          // Hold the previous command as the initial guess for the local rollout.
          ResidualModel::Input input;
          input<< rot.row(2).transpose(), command.head<3>(), angles;
          correction=heading*learner.correction(learner.features(input));
          command=mpc.solve(t-helix_start,tip,H,drift_velocity,angles,yaw,yaw_start,correction);
          command.head<3>()=command.head<3>().cwiseMax(Vec(-.6,-.4,-.6)).cwiseMin(Vec(.6,.4,.6));
          for(int i=0;i<6;++i) {
            auto j=arm[i];
            double lo=m->jnt_range[2*j.id],hi=m->jnt_range[2*j.id+1];
            command[i+3]=std::clamp(command[i+3],std::clamp((lo-angles[i])/.02,-1.5,1.5),
                                    std::clamp((hi-angles[i])/.02,-1.5,1.5));
          }
          input.segment<3>(3)=command.head<3>();
          previous_features=learner.features(input);
          previous_pos=pos;
          previous_heading=heading;
          previous_linear_command=Vec(command[0],command[1],0);
          have_transition=true;
        }
        solve_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
        if(!command.allFinite()) throw std::runtime_error("Nonfinite MPC command");
        const auto policy_start=std::chrono::steady_clock::now();
        target=policy.step(d,joints,rot,command[0],command[1],command[2]);
        const auto policy_end=std::chrono::steady_clock::now();
        if(snapshot && *snapshot!=paper_model::frozen_observation(policy.last_input(),true))
          throw std::runtime_error("Preview differs from dispatched policy observation");
        if(recorder) {
          if(tick<end_tick && snapshot) recorder->dispatch(tick,state,*snapshot,command);
          if(shadow) {
            using Microseconds=std::chrono::duration<double,std::micro>;
            shadow->timing(tick,solve_us,Microseconds(policy_end-policy_start).count(),
                Microseconds(std::chrono::steady_clock::now()-control_start).count());
            if(tick==end_tick) shadow->save(path);
          }
          if(tick==end_tick) recorder->save(path+".transitions.csv");
        }
      }
      vx=command[0];
    }
    if(mode=="response" && tick%10==0) {
      command=trial->command(tick);
      if(recorder) {
        paper_model::State state;
        state.head<6>()<<pos,yaw,pitch,std::atan2(rot(2,1),rot(2,2));
        for(int j=0;j<6;++j) state[6+j]=d->qpos[arm[j].q];
        recorder->observe(tick,state);
        if(tick==trial->end_tick()) recorder->save(path+".transitions.csv");
        else if(auto o=policy.preview(d,joints,rot)) recorder->dispatch(tick,state,*o,command);
      }
      target=policy.step(d,joints,rot,command[0],command[1],command[2]);
    }
    if(mode=="walk") {
      vx=.2*ramp(t-1);
      if(t>=5) {mode="stop";stop_x=pos.x();}
    }
    if(mode=="stop" || mode=="landing") {
      if(experiment!="stance") vx=.2*(1-ramp((t-5)/.6));
      bool slow=Eigen::Map<Vec>(d->qvel).norm()<.09 && Eigen::Map<Vec>(d->qvel+3).norm()<.25;
      if(mode=="stop" && t>6.8 && slow && vx==0 && contact.size()<4) {
        mode="landing";
        landing_time=t;
        landing_start=target;
      }
      if(mode=="landing") {
        double w=ramp((t-landing_time)/1.0);
        for(int i=0;i<12;++i) target[i]=(1-w)*landing_start[i]+w*policy.home[i];
      }
      stable=(vx==0 && slow && contact.size()==4)?stable+m->opt.timestep:0;
      if(stable>=.15) {
        mode="stance"; initial_pitch=pitch; entry=t;origin=pos;initial_rot=rot;tcp_start=tip;
        for(int k=0;k<4;++k) anchors[k]=Eigen::Map<Vec>(d->geom_xpos+3*feet[k]);
        double yaw=std::atan2(initial_rot(1,0),initial_rot(0,0));
        goal=origin+Eigen::AngleAxisd(yaw,Vec::UnitZ())*Vec(goal_forward,0,0); goal.z()=goal_z;
        if(experiment=="stance") stop_x=walk_start;
        std::cout<<"Stopped at "<<t<<" s; travel "<<pos.x()-walk_start<<" m; braking "<<pos.x()-stop_x<<" m\n";
        if(experiment.rfind("walk",0)==0) return pos.x()-walk_start>.3 && std::abs(d->qpos[arm[1].q]-folded[1])<.05 ? 0:2;
      }
    }
    if(mode=="calibrate" || mode=="walk" || (mode=="stop" && experiment!="stance")) {
      if(tick%10==0) target=policy.step(d,joints,rot,vx);
    }
    for(int i=0;i<12;++i) {
      auto j=joints[i];
      d->ctrl[j.actuator]=policy.kp[i]*(target[i]-d->qpos[j.q])-policy.kd[i]*d->qvel[j.v];
    }
    double pitch_ref=0,slip=0;
    Vec ref=tip;
    // Integrate a bounded shoulder velocity reference while the legs keep walking.
    if(experiment=="walk_arm" && mode=="walk" && t>=2 && t<4)
      folded[1]=std::min(0.65,folded[1]+0.20*m->opt.timestep);
    Eigen::Matrix<double,6,1> arm_torque;
    for(int i=0;i<6;++i) {
      auto j=arm[i];
      arm_torque[i]=d->qfrc_bias[j.v]+55*(folded[i]-d->qpos[j.q])-4*d->qvel[j.v];
    }
    if(mode=="helix") {
      if(tune) ref=mpc.start+paper_model::selection_offset(t-helix_start);
      else ref=mpc.reference(t-helix_start);
      for(int i=0;i<6;++i) {
        auto j=arm[i];
        arm_torque[i]=d->qfrc_bias[j.v]+8*(command[i+3]-d->qvel[j.v]);
      }
      // Keep the first revolution as adaptation and report the remaining laps.
      const int elapsed=tick-500;
      if(disturbance) {
        for(int axis=0;axis<3;++axis) {
          if(!apply_disturbance || (force_axis>=0 && force_axis!=axis)) continue;
          const int after=tick-(2250+axis*2000);
          if(after>=0 && after<1750 && recovered[axis]<0) {
            recovery_streak[axis]=(tip-ref).norm()<=.01?recovery_streak[axis]+1:0;
            if(recovery_streak[axis]>=100) recovered[axis]=(after-99)*m->opt.timestep;
          }
        }
        if(tick==8000) {
          std::cout<<"Recovery X/Y/Z seconds (-1 = missed): "<<recovered[0]<<" "<<recovered[1]<<" "<<recovered[2]<<"\n";
          if(!apply_disturbance) return 0;
          if(force_axis>=0) return recovered[force_axis]>=0?0:2;
          return *std::min_element(recovered.begin(),recovered.end())>=0?0:2;
        }
      }
      if(!disturbance && elapsed>=2500 && tick<end_tick && tick%10==0)
        circle_errors[(elapsed-2500)/2500].push_back((tip-ref).norm());
      if(!disturbance && tick==end_tick) {

        for(auto& samples:circle_errors) {
          std::sort(samples.begin(),samples.end());
          if(samples.size()!=250) throw std::runtime_error("Incomplete revolution");
          double mean=std::accumulate(samples.begin(),samples.end(),0.)/samples.size();
          std::cout<<"World TCP per revolution: mean "<<mean<<" m, P95 "<<samples.at(static_cast<size_t>(std::ceil(.95*samples.size()))-1)<<" m, max "<<samples.back()<<" m\n";

        }
        return 0;
      }
    }
    if(mode=="stance") {
      double age=t-entry;
      double blend=ramp(age/3.)*(1-ramp((age-5)/3.));
      if(picking) blend=ramp(age/2.);
      pitch_ref=initial_pitch+(pitch_cmd-initial_pitch)*blend;
      pitch_integral=std::clamp(pitch_integral+(pitch_ref-pitch)*m->opt.timestep,-.12,.12);
      Mat desired=initial_rot*Eigen::AngleAxisd(pitch_ref-initial_pitch+pitch_integral,Vec::UnitY()).toRotationMatrix();
      for(int k=0;k<4;++k) {
        Vec foot=Eigen::Map<Vec>(d->geom_xpos+3*feet[k]);
        Vec foot_goal=pos+rot*desired.transpose()*(anchors[k]-origin);
        mj_jacGeom(m,d,jac.data(),nullptr,feet[k]);
        auto leg_jac=J.middleCols<3>(joints[k*3].v);
        Vec vel=leg_jac*Eigen::Map<Vec>(d->qvel+joints[k*3].v);
        Vec force=2800*(foot_goal-foot)-32*vel;
        force.z()-=m->body_subtreemass[base]*9.81/4;
        Vec tau=leg_jac.transpose()*force;
        for(int l=0;l<3;++l) {
          auto j=joints[3*k+l];
          double weight=ramp(age/.20);
          d->ctrl[j.actuator]=(1-weight)*d->ctrl[j.actuator]+weight*(tau[l]+d->qfrc_bias[j.v]);
        }
        slip=std::max(slip,(foot-anchors[k]).head<2>().norm());
      }
      max_slip=std::max(max_slip,slip);
      ref=tcp_start+(goal-tcp_start)*blend;
      mj_jacSite(m,d,jac.data(),nullptr,tcp);
      Eigen::Matrix<double,3,6> A=J.middleCols<6>(arm[0].v);
      Vec tcp_vel=J*Eigen::Map<Eigen::VectorXd>(d->qvel,m->nv);
      Eigen::Matrix<double,6,1> dq=A.transpose()*(A*A.transpose()+.0004*Mat::Identity()).ldlt().solve(Vec(5*(ref-tip)-.15*tcp_vel)).eval();
      for(int i=0;i<6;++i) {
        auto j=arm[i];
        arm_torque[i]=d->qfrc_bias[j.v]+8*(std::clamp(dq[i],-1.2,1.2)-d->qvel[j.v]);
      }
      if(picking) {
        Mat R=Eigen::Map<Mat>(d->xmat+9*wrist);
        Vec pinch=Eigen::Map<Vec>(d->xpos+3*wrist)+R*Vec(0,0,.126);
        pick_task->step(m,d,pinch);
        if(pick_task->done) return 0;
        ref=pick_task->ref;
        std::vector<double> jr(3*m->nv);
        mj_jac(m,d,jac.data(),jr.data(),pinch.data(),wrist);
        Eigen::Map<Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor>> angular(jr.data(),3,m->nv);
        Eigen::Matrix<double,6,6> full;
        full.topRows<3>()=J.middleCols<6>(arm[0].v);
        full.bottomRows<3>()=.18*angular.middleCols<6>(arm[0].v);
        Mat goal_R=Eigen::AngleAxisd(std::acos(-1.),Vec::UnitY()).toRotationMatrix();
        Eigen::AngleAxisd angle(goal_R*R.transpose());
        Eigen::Matrix<double,6,1> twist;
        twist.head<3>()=5*(ref-pinch);
        twist.tail<3>()=.18*4*angle.angle()*angle.axis();
        Eigen::Matrix<double,6,1> speed=full.transpose()*(full*full.transpose()+.00015*Eigen::Matrix<double,6,6>::Identity()).ldlt().solve(twist);
        for(int i=0;i<6;++i) {
          auto j=arm[i];
          arm_torque[i]=d->qfrc_bias[j.v]+8*(std::clamp(speed[i],-1.5,1.5)-d->qvel[j.v]);
        }
        for(int i=0;i<2;++i) {
          auto finger=joint(m,i?"finger2":"finger1");
          double opening=pick_task->closed?-.005:.041;
          d->ctrl[finger.actuator]=450*((i?-1:1)*opening-d->qpos[finger.q])-4*d->qvel[finger.v];
        }
      }
      if(age>=4.5 && age<=5) {goal_error=(tip-goal).norm(); reached=reached && goal_error<.025 && contact.size()==4 && other_ground==0 && std::abs(pitch-pitch_ref)<.04;}
      if(!picking && age>=9) {
        std::cout<<"Reach error "<<goal_error<<" m; return error "<<(tip-tcp_start).norm()<<" m; max foot displacement "<<max_slip<<" m\n";
        return reached && (tip-tcp_start).norm()<.03 && max_slip<.035 ? 0:2;
      }
    }
    for(int i=0;i<6;++i) d->ctrl[arm[i].actuator]=arm_torque[i];
    if(tick%10==0) {
      if(measuring) {
        if(tick>=500) {
          paper_model::State state;
          state.head<6>()<<pos,yaw,pitch,std::atan2(rot(2,1),rot(2,2));
          for(int j=0;j<6;++j) state[6+j]=d->qpos[arm[j].q];
          trial->record(csv,tick,state,tip);
          if(tick==trial->end_tick()) return 0;
        }
      } else {
        double margin=10;
        for(auto j:arm) margin=std::min({margin,d->qpos[j.q]-m->jnt_range[2*j.id],m->jnt_range[2*j.id+1]-d->qpos[j.q]});
        csv<<t<<','<<mode<<','<<vx<<','<<pos.x()<<','<<pos.y()<<','<<pos.z()<<','<<d->qvel[0]<<','<<pitch<<','<<pitch_ref<<','<<contact.size()<<','<<slip<<','<<tip.x()<<','<<tip.y()<<','<<tip.z()<<','<<ref.x()<<','<<ref.y()<<','<<ref.z()<<','<<(tip-ref).norm()<<','<<margin<<','<<other_ground<<','<<folded[1]<<','<<d->qpos[arm[1].q]<<','<<command[1]<<','<<command[2]<<','<<solve_us<<','<<method<<','<<(learned?diagnostics.residual:learner.observed)<<','<<(learned?diagnostics.innovation:learner.error)<<','<<(learned?diagnostics.rho:learner.rho)<<','<<(learned?correction_speed:correction.norm())<<','<<experiment<<','<<mount<<','<<force.x()<<','<<force.y()<<','<<force.z();
        if(pick_task) csv<<','<<pick_task->target_index()<<','<<pick_task->phase()<<','<<pick_task->measured.x()<<','<<pick_task->measured.y()<<','<<pick_task->measured.z()<<','<<pick_task->bilateral;
        else csv<<",-1,0,0,0,0,0";
        csv<<','<<std::atan2(rot(2,1),rot(2,2))<<','<<backend<<','<<bound_error<<','<<shooting_defect<<','<<shifted_warm_start<<'\n';
      }
      geometry_msgs::msg::PointStamped msg;
      msg.header.frame_id="world"; msg.header.stamp=rclcpp::Time(int64_t(t*1e9));
      msg.point.x=tip.x(); msg.point.y=tip.y(); msg.point.z=tip.z();
      tcp_pub->publish(msg);
      rosgraph_msgs::msg::Clock clock;
      clock.clock=msg.header.stamp; clock_pub->publish(clock);
      if(viewer) {
        if(!viewer->render(m,d,helix && mode=="helix"?ref.data():nullptr,tip.data())) throw std::runtime_error("Viewer closed");
        std::this_thread::sleep_until(wall_start+std::chrono::duration<double>(t));
      }
    }
    mj_step(m,d);
  }
  throw std::runtime_error("Experiment timed out in "+mode);
  } catch(...) {
    if(capture && recorder && shadow) {
      recorder->save(path+".partial.csv");
      shadow->save(path);
    }
    throw;
  }
}

int main(int argc,char** argv) {
  try {
    if(argc<4) throw std::runtime_error("Usage: phase_one SHARE EXPERIMENT OUTPUT.csv");
    rclcpp::init(argc,argv);
    int result=run(argv[1],argv[2],argv[3],std::make_shared<rclcpp::Node>("phase_one"));
    rclcpp::shutdown();
    return result;
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
