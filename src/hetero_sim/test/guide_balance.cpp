#include "locomotion.hpp"
#include "guide_handoff.hpp"
#include "mpc_control.hpp"
#include <iostream>
using namespace guide;
void check(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
int main(int argc,char** argv) {
  if(argc!=3)return 1;
  Composite body;
  body.com<<0,0,.33;
  body.mass=20;
  body.inertia.setIdentity();
  FootMatrix feet,f;
  feet<<.2,.2,-.2,-.2,.14,-.14,.14,-.14,0,0,0,0;
  BalanceQP qp;
  Contacts contact{true,true,true,true};
  auto solve=[&](Vector3 acc=Vector3::Zero()){
    return qp.solve(body,feet,contact,acc,Vector3::Zero(),Vector3::Zero(),{0,0,-9.81},f);
  };
  check(solve(),"symmetric allocation");
  check((f.row(2).array()-49.05).abs().maxCoeff()<.1,"equal load");
  body.com.x()=.06;
  for(int i=0;i<10;++i) check(solve(),"load transfer");
  check(f(2,0)>f(2,2)+25,"forward COM should load front feet");
  body.com<<0,.035,.33;
  for(int i=0;i<10;++i)check(solve(),"lateral transfer");
  check(f(2,0)>f(2,1)+20 && f(2,2)>f(2,3)+20,"left load transfer");
  check(solve({20,0,0}),"friction saturation");
  for(int i=0;i<4;++i)check(std::abs(f(0,i))<=.4*f(2,i)+1e-6,"friction cone");
  contact[2]=false;
  check(solve() && f.col(2).isZero(),"airborne foot must be unloaded");
  contact.fill(false);
  check(!solve() && f.isZero(),"no support");
  // Static model snapshots only. No mj_step or running ROS nodes.
  char err[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,err,sizeof(err)),mj_deleteModel);
  check(bool(m),err);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData);
  const int base=lookup(m.get(),mjOBJ_BODY,"base_link");
  const int floor=lookup(m.get(),mjOBJ_GEOM,"floor");
  Support support{m.get(),base};
  std::vector<Joint> joints;
  for(int i=0;i<4;++i) {
    support.feet[i]=lookup(m.get(),mjOBJ_GEOM,legs[i]);
    for(auto part:{"hip","thigh","calf"})joints.push_back(joint(m.get(),std::string(legs[i])+"_"+part));
  }
  d->qpos[0]=-.55;
  d->qpos[2]=.334;
  for(int i=0;i<12;++i)d->qpos[joints[i].q]=locomotion::stand[i];
  auto snapshot=[&](){
    mj_forward(m.get(),d.get());
    Composite b=composite(m.get(),d.get(),base);
    check(std::abs(b.mass-20.2424)<.01,"incorrect subtree mass");
    Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> momentum(3,m->nv);
    mj_angmomMat(m.get(),d.get(),momentum.data(),base);
    const Mat R=Eigen::Map<const Mat>(d->xmat+9*base);
    check((b.inertia-momentum.middleCols<3>(3)*R.transpose()).norm()<1e-8,"inertia vs MuJoCo");
    return b;
  };
  auto folded=snapshot();
  for(int i=0;i<6;++i){
    const double ready[]={0.,1.776,-.587,0.,-1.10,0.};
    d->qpos[joint(m.get(),"link"+std::to_string(i+1)).q]=ready[i];
  }
  auto extended=snapshot();
  check((extended.com-folded.com).norm()>.01 && (extended.inertia-folded.inertia).norm()>.01,"Piper coupling");
  for(int k=0;k<d->ncon;++k) {
    const auto& c=d->contact[k];
    for(int i=0;i<4;++i)
      if((c.geom1==floor && c.geom2==support.feet[i]) || (c.geom2==floor && c.geom1==support.feet[i]))
        support.contactIndex[i]=k;
  }
  auto backend=locomotion::create("guide","",false);
  Mat R=Mat::Identity();
  locomotion::State state{d.get(),joints,R,0,.002,0,support};
  locomotion::Command cmd{};
  backend->step(state,cmd);
  check(!backend->balance()->solved,"unarmed");
  state.support.enabled=true;
  Legs tau{};
  for(int k=0;k<250;++k)tau=backend->step(state,cmd);
  auto report=backend->balance();
  check(report->solved && report->blend==1,"four foot balance");
  Eigen::VectorXd constraint=Eigen::VectorXd::Zero(m->nv);
  for(int i=0;i<4;++i) {
    const auto& c=d->contact[support.contactIndex[i]];
    mj_applyFT(m.get(),d.get(),report->forces.col(i).data(),nullptr,c.pos,m->geom_bodyid[support.feet[i]],constraint.data());
  }
  for(int i=0;i<12;++i) {
    int v=joints[i].v;
    check(std::abs(tau[i]+constraint[v]-d->qfrc_bias[v])<1e-8,"joint torque sign or order");
  }
  std::cout<<"mass "<<extended.mass<<" COM change "<<(extended.com-folded.com).transpose()
           <<" Fz "<<report->forces.row(2)<<std::endl;
  // Static snapshots, real coordinator, OCS2, Guide and QP. No mj_step.
  {
    auto params=whole_body::Parameters::load(argv[2]);
    params.useGuide();
    check(params.walk.height==.33 && params.walk.pitch==0,"Guide nominal pose");
    whole_body::Kin kin(m.get());
    whole_body::Controller mpc(kin,params);
    whole_body::Physical x;
    x<<-.55,0,.334,0,0,0,0,1.776,-.587,0,-1.1,0;
    Coordinator gate(true);
    Handoff h;
    whole_body::Feedback feedback;
    state.support.coordinated=true;
    double t=0;
    auto apply=[&](const Motion& input,int ticks) {
      for(int k=0;k<ticks;++k) {
        t+=.002;
        guideHandoff(h,*report,input,t,.002,0,true,4);
        state.support.pitchTarget=h.pitch_ref;
        cmd.velocity=h.velocity;
        backend->step(state,cmd);
        check(report->solved,"coordinated QP");
        guideFeedback(h,*report);
        check(h.pitch_ref==0 || (h.velocity==Speed{} && !report->moving),"exclusive pitch");
      }
    };
    Motion drive;
    drive.mode=Motion::WALK;
    drive.base_velocity={.6,0,0};
    check(gate.input("navigation",drive,t),"navigation input");
    apply(gate.command(),1);
    check(h.velocity[0]>.0009 && h.velocity[0]<.0011,"first slew step passed");
    for(int i=0;i<5;++i) {
      check(gate.input("navigation",drive,t),"navigation renewal");
      apply(gate.command(),100);
    }
    check(h.velocity[0]==.4,"applied Guide cap");
    check(gate.start(t) && !gate.input("navigation",drive,t),"navigation preempted");
    whole_body::Goal g;
    g.session_id=gate.session;
    g.mode=Motion::STANCE;
    const auto pose=kin.evaluate(x);
    const Eigen::Quaterniond q(pose.linear());
    g.orientation_wxyz={q.w(),q.x(),q.y(),q.z()};
    g.position={pose(0,3),pose(1,3),pose(2,3)-.04};
    g.guided=true;
    g.pitch_reference=.19;
    std::copy_n(x.data()+6,6,g.arm_reference.begin());
    bool pitched=false;
    for(int i=0;i<100;++i) {
      check(mpc.accept(g,gate,t),"stance goal");
      const auto motion=mpc.update(gate,h,x,true,feedback);
      check(!feedback.mpc_active || h.mode=="stance","wait for stance");
      apply(motion,10);
      pitched|=std::abs(h.pitch_ref)>1e-4;
    }
    check(pitched && feedback.mpc_active && h.mode=="stance","standing MPC pitch");
    g.mode=Motion::WALK;
    g.guided=false;
    g.park=true;
    g.parking_xy_yaw={-.35,0,0};
    for(int i=0;i<100;++i) {
      check(mpc.accept(g,gate,t),"walk goal");
      const auto motion=mpc.update(gate,h,x,true,feedback);
      check(!feedback.mpc_active || h.mode=="walk","wait for recovery");
      apply(motion,10);
    }
    check(feedback.mpc_active && h.velocity[0]>.01,"walking MPC speed");
    gate.expire(t+.4);
    apply(mpc.update(gate,h,x,true,feedback),500);
    check(!feedback.mpc_active && !report->moving && h.velocity==Speed{},"expired skill stop");
    state.support.coordinated=false;
  }
  // Exercise the pitch interlock with independent desired and measured angles.
  for(double sign:{1.,-1.}) {
    state.support.pitchTarget=sign*.5;
    for(int k=0;k<450;++k) {
      const double last=report->pitch;
      backend->step(state,cmd);
      check(report->solved && std::abs(report->pitch-last)<=.000501,"pitch slew");
    }
    check(std::abs(report->pitch-sign*whole_body::guide_magnitude[3])<1e-8,"standing pitch bounds");
    check(std::string(report->mode)=="pitch_stand","tilted stance");
    Eigen::Map<Mat> actual(d->xmat+9*base);
    const Mat original=actual;
    actual=Eigen::AngleAxisd(sign*.10,Vector3::UnitY()).toRotationMatrix();
    cmd.velocity={.2,0,0};
    for(int k=0;k<420;++k) {
      backend->step(state,cmd);
      check(std::string(report->mode)=="leveling","no steps until physically level");
    }
    check(report->pitch==0,"zero pitch before walking");
    actual=original;
    for(int k=0;k<70;++k)backend->step(state,cmd);
    check(std::string(report->mode)=="trot" && report->pitch==0,"level then walk");
    state.support.pitchTarget=0;
    cmd.velocity={};
    for(int k=0;k<300;++k)backend->step(state,cmd);
  }
  const int knee=2*joints[2].id+1;
  const double saved=m->jnt_range[knee];
  m->jnt_range[knee]=-1.9;
  state.support.pitchTarget=.1;
  backend->step(state,cmd);
  check(report->pitch==0 && std::string(report->mode)=="pitch_limit","IK range guard");
  m->jnt_range[knee]=saved;
  state.support.pitchTarget=0;
  // Feed stationary snapshots to isolate scheduling from closed-loop dynamics.
  for(Point input:{Point{.2,0,0},Point{0,-.15,0},Point{0,0,.25}}) {
    cmd.velocity=input;
    bool first=false,second=false;
    for(int k=0;k<360;++k) {
      tau=backend->step(state,cmd);
      check(report->solved && std::string(report->mode)=="trot","trot allocation");
      for(double t:tau) check(std::isfinite(t),"swing torque");
      const auto& F=report->forces;
      first|=F.col(0).isZero() && F.col(3).isZero() && F(2,1)>5 && F(2,2)>5;
      second|=F.col(1).isZero() && F.col(2).isZero() && F(2,0)>5 && F(2,3)>5;
    }
    check(first && second,"both diagonal pairs");
    cmd.velocity={};
    for(int k=0;k<300;++k) backend->step(state,cmd);
    check(report->solved && std::string(report->mode)=="balance_stand","stop and settle");
  }
  state.support.contactIndex[2]=-1;
  backend->step(state,cmd);
  check(report->solved && report->forces.col(2).isZero(),"three contact allocation");
  state.support.contactIndex.fill(-1);
  backend->step(state,cmd);
  check(!report->solved && report->blend==0,"contact loss");
  state.support=support;
  state.support.enabled=true;
  cmd.velocity={.25,0,0};
  for(int k=0;k<300;++k)backend->step(state,cmd);
  state.support.contactIndex.fill(-1);
  for(int k=0;k<55;++k)backend->step(state,cmd);
  check(!report->solved && report->blend==0,"lost support during trot");
  d->qpos[3]=std::cos(.4);d->qpos[6]=std::sin(.4);
  snapshot();
}
