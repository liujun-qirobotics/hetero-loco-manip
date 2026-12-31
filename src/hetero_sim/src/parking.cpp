#include "parking.hpp"
#include "joints.hpp"
#include "whole_body_dynamics.hpp"
#include <Eigen/SVD>

namespace parking {
namespace {
constexpr double pi=3.141592653589793;
constexpr double margin=.035;
double wrap(double yaw) {return std::remainder(yaw,2*pi);}
Arm error(const Pose& desired,const Pose& actual) {
  Eigen::AngleAxisd diff(desired.linear()*actual.linear().transpose());
  Arm e;
  e<<desired.translation()-actual.translation(),diff.angle()*diff.axis();
  return e;
}
}
Planner::Planner(const mjModel* scene,bool guide):
  model(mj_copyModel(nullptr,scene),mj_deleteModel),
  data(mj_makeData(model.get()),mj_deleteData),kin(scene),guide_(guide) {
  auto m=model.get();
  base=lookup(m,mjOBJ_BODY,"base_link");
  mount=lookup(m,mjOBJ_BODY,"Piper");
  for(int i=0;i<6;++i) arm[i]=joint(m,"link"+std::to_string(i+1)).q;
  // Frozen stance envelope for collision queries; never edit the running simulator.
  for(auto leg:legs) {
    data->qpos[joint(m,std::string(leg)+"_thigh").q]=.67;
    data->qpos[joint(m,std::string(leg)+"_calf").q]=-1.3;
  }
  data->qpos[joint(m,"finger1").q]=.035;
  data->qpos[joint(m,"finger2").q]=-.035;
  for(int i=0;i<m->ngeom;++i)
    if(m->geom_bodyid[i]>=mount && m->body_rootid[m->geom_bodyid[i]]==base)
      m->geom_margin[i]=std::max(m->geom_margin[i],.020);
}
bool Planner::collision(const State& x,double& clearance) {
  auto m=model.get();
  auto d=data.get();
  const Eigen::Quaterniond q(paper_model::worldBase(x).linear());
  auto p=d->qpos+m->jnt_qposadr[m->body_jntadr[base]];
  Eigen::Map<Vec3>(p+0)=x.head<3>();
  p[3]=q.w();
  Eigen::Map<Vec3>(p+4)=q.vec();
  for(int i=0;i<6;++i) d->qpos[arm[i]]=x[6+i];
  mj_fwdPosition(m,d);
  for(int i=0;i<d->ncon;++i) {
    auto& c=d->contact[i];
    int a=m->geom_bodyid[c.geom1],b=m->geom_bodyid[c.geom2];
    bool ra=m->body_rootid[a]==base,rb=m->body_rootid[b]==base;
    if(!ra && !rb) continue;
    // Leg joints are fixed in this envelope, not solved as terrain contacts.
    if(ra && rb && a<mount && b<mount) continue;
    if((m->geom_type[c.geom1]==mjGEOM_PLANE && b<mount && b!=base) ||
       (m->geom_type[c.geom2]==mjGEOM_PLANE && a<mount && a!=base)) continue;
    if(c.dist<.004) return true;
    clearance=std::min(clearance,c.dist);
  }
  return false;
}

bool Planner::solvePose(State& x,const Pose& goal) const {
  using Matrix=Eigen::Matrix<double,6,6>;
  for(int iter=0;iter<45;++iter) {
    paper_model::PoseJac jac;
    Arm e=error(goal,kin.evaluate(x,&jac));
    if(e.head<3>().norm()<.001 && e.tail<3>().norm()<.008) return true;
    Matrix A=jac.rightCols<6>();
    A.bottomRows<3>()*=.18;
    e.tail<3>()*=.18;
    Arm dq=A.transpose()*(A*A.transpose()+.0001*Matrix::Identity()).ldlt().solve(e);
    if(!dq.allFinite()) return false;
    dq/=std::max(1.,dq.cwiseAbs().maxCoeff()/.22);
    Arm next=(x.tail<6>()+dq).cwiseMax(kin.lower+Arm::Constant(margin))
                             .cwiseMin(kin.upper-Arm::Constant(margin));
    if((next-x.tail<6>()).norm()<1e-7) return false;
    x.tail<6>()=next;
  }
  return false;
}

bool Planner::validate(const State& start,const Task& task,Candidate& c,Result& stats) {
  State x=start;
  x[0]=c.parking[0]; x[1]=c.parking[1]; x[3]=c.parking[2]; x[4]=c.pitch;
  const double bearing=std::atan2(task.grasp(1,3)-x[1],task.grasp(0,3)-x[0]);
  x.tail<6>()<<wrap(bearing-x[3]),1.85,-.8,0,.4,0;
  const int down=std::ceil(task.pre/.01),up=std::ceil(task.lift/.01);
  c.grasp_index=down;
  double mobility=1;
  for(int i=0;i<=down+up;++i) {
    Pose goal=task.grasp;
    goal(2,3)+=i<=down?task.pre*(down-i)/down:task.lift*(i-down)/up;
    if(!solvePose(x,goal)) {++stats.ikFailures;return false;}
    const State& prev=i?c.path.back():start;
    const double jump=(x.tail<6>()-prev.tail<6>()).cwiseAbs().maxCoeff();
    if(i && jump>.20) {++stats.jumps;return false;}
    // Sample the transfer and intermediate joint angles, not just IK endpoints.
    const int n=std::max({1,int(std::ceil(jump/.08)),
        int(std::ceil((x.head<2>()-prev.head<2>()).norm()/.03)),
        int(std::ceil(std::abs(wrap(x[3]-prev[3]))/.08))});
    for(int j=1;j<=n;++j) {
      State s=prev+(x-prev)*(double(j)/n);
      s[3]=prev[3]+wrap(x[3]-prev[3])*j/n;
      if(collision(s,c.clearance)) {++stats.blockedPaths;return false;}
    }
    paper_model::PoseJac J;
    Arm e=error(goal,kin.evaluate(x,&J));
    c.position_error=std::max(c.position_error,e.head<3>().norm());
    c.angle_error=std::max(c.angle_error,e.tail<3>().norm());
    c.margin=std::min({c.margin,(x.tail<6>()-kin.lower).minCoeff(),(kin.upper-x.tail<6>()).minCoeff()});
    if(i==0 || i==down || i==down+up) {
      Eigen::Matrix<double,6,6> A=J.rightCols<6>();
      A.bottomRows<3>()*=.18;
      mobility=std::min(mobility,A.jacobiSvd().singularValues().minCoeff());
    }
    c.path.push_back(x);
  }
  c.score=(x.head<2>()-start.head<2>()).norm()+.18*std::abs(wrap(x[3]-start[3]))+
          .32*std::abs(c.pitch)+.014/(.04+c.margin)+.002/(.01+mobility)+.0002/(.005+c.clearance);
  return true;
}

Result Planner::search(const State& start,const Task& task,bool verify) {
  if(!start.allFinite() || !task.grasp.matrix().allFinite() ||
     !task.grasp.linear().isUnitary(1e-6) || task.grasp.linear().determinant()<0 ||
     !(task.pre>0 && task.pre<=.4 && task.lift>0 && task.lift<=.4))
    throw std::invalid_argument("Invalid parking request");
  Result result;
  const auto target=task.grasp.translation();
  std::vector<double> pitches{0.,.065,whole_body::planned_pitch_limit,-.065,-whole_body::planned_pitch_limit};
  if(guide_) {
    pitches.push_back(whole_body::guide_planned_pitch);
    pitches.push_back(-whole_body::guide_planned_pitch);
  }
  auto evaluate=[&](const Vec3& b) {
    if((b.head<2>()-start.head<2>()).norm()>.85 || std::abs(wrap(b.z()-start[3]))>1.3) return;
    ++result.evaluated;
    Candidate best;
    const int priorBlocked=result.blockedPaths;
    for(double pitch:pitches) {
      Candidate c;
      c.parking=b; c.pitch=pitch;
      if(validate(start,task,c,result) && (best.path.empty() || c.score<best.score)) best=std::move(c);
    }
    if(!best.path.empty()) {
      if(task.preferFrontal && !verify) {
        // Typical approach stops 1-3 cm short. Prefer ~45 cm actual separation.
        const Vec3 delta=target-Vec3(b.x(),b.y(),target.z());
        const double forward=delta.x()*std::cos(b.z())+delta.y()*std::sin(b.z());
        const double lateral=delta.y()*std::cos(b.z())-delta.x()*std::sin(b.z());
        best.score+=4.*std::abs(forward-.43)+2.*std::abs(lateral);
      }
      result.region.push_back(std::move(best));
    }
    else if(result.blockedPaths>priorBlocked) ++result.collisions;
  };
  evaluate(Vec3(start[0],start[1],start[3]));
  if(!verify) {
    if(task.preferFrontal) {
      for(double d:{.42,.43,.44,.45,.46})
        evaluate(Vec3(target.x()-d*std::cos(task.heading),
                      target.y()-d*std::sin(task.heading),task.heading));
    }
    const double bearing=std::atan2(target.y()-start[1],target.x()-start[0]);
    for(double offset:{0.,-.20,.20,-.4,.4}) for(int i=0;i<=10;++i) {
      const double d=.30+.035*i,angle=bearing+offset;
      for(double turn:{0.,-.12,.12})
        evaluate(Vec3(target.x()-d*std::cos(angle),target.y()-d*std::sin(angle),wrap(angle+turn)));
    }
  }
  std::stable_sort(result.region.begin(),result.region.end(),[](auto& a,auto& b){return a.score<b.score;});
  return result;
}
}
