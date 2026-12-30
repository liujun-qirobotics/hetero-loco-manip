#include "paper_kinematics.hpp"
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <vector>

namespace paper_model {
namespace pin=pinocchio;
struct Kinematics::Impl {
  // Keep the historical floating-point operation order for the 9-input benchmark.
  struct Link {Pose fixed; int joint; Vec3 axis,anchor; double zero;};
  std::vector<Link> chain;
  Pose site=Pose::Identity();
  Pose legacy(const State& x,PoseJac* jac=nullptr) const {
    Pose T=Pose::Identity();
    T.translation()=x.head<3>();
    std::array<Vec3,9> axes,origins;
    const std::array<Vec3,3> zyx{Vec3::UnitZ(),Vec3::UnitY(),Vec3::UnitX()};
    for(int k=0;k<3;++k) {
      axes[k]=T.linear()*zyx[k]; origins[k]=T.translation();
      T.rotate(Eigen::AngleAxisd(x[k+3],zyx[k]));
    }
    for(const auto& link:chain) {
      T=T*link.fixed;
      if(link.joint<0) continue;
      int i=link.joint;
      T.translate(link.anchor);
      axes[3+i]=T.linear()*link.axis; origins[3+i]=T.translation();
      T.rotate(Eigen::AngleAxisd(x[6+i]-link.zero,link.axis)); T.translate(-link.anchor);
    }
    T=T*site;
    if(jac) {
      jac->setZero(); jac->topLeftCorner<3,3>().setIdentity();
      for(int k=0;k<9;++k) {
        jac->block<3,1>(0,k+3)=axes[k].cross(T.translation()-origins[k]);
        jac->block<3,1>(3,k+3)=axes[k];
      }
    }
    return T;
  }
  pin::Model model;
  std::unique_ptr<pin::Data> data;
  Pose mount,tool;
  Arm offset;
  Impl()=default;
  Impl(const Impl& other):chain(other.chain),site(other.site),model(other.model),data(std::make_unique<pin::Data>(model)),
    mount(other.mount),tool(other.tool),offset(other.offset) {}
};

Kinematics::~Kinematics()=default;
Kinematics::Kinematics(const Kinematics& k):impl(std::make_unique<Impl>(*k.impl)),lower(k.lower),upper(k.upper) {}
Kinematics& Kinematics::operator=(const Kinematics& k) {
  if(this!=&k) {
    impl=std::make_unique<Impl>(*k.impl);
    lower=k.lower;
    upper=k.upper;
  }
  return *this;
}

// Compile a fixed-base six-axis chain from the SAME compiled model as MuJoCo.
// Fold fixed bodies into the next joint placement and retain the TCP offset.
Kinematics::Kinematics(const mjModel* m,Backend backend):impl(std::make_unique<Impl>()) {
  const int base=mj_name2id(m,mjOBJ_BODY,"base_link");
  const int mount=mj_name2id(m,mjOBJ_BODY,"Piper");
  const int tcp=mj_name2id(m,mjOBJ_SITE,"grasp_tcp");
  if(base<0 || mount<0 || tcp<0 || m->body_parentid[mount]!=base || m->body_jntnum[mount])
    throw std::invalid_argument("Expected base_link -> fixed Piper mount and grasp_tcp");
  impl->mount=transform(m->body_pos+3*mount,m->body_quat+4*mount);
  std::vector<int> chain;
  for(int b=m->site_bodyid[tcp];b!=mount;b=m->body_parentid[b]) {
    if(!b) throw std::invalid_argument("TCP outside Piper subtree");
    chain.push_back(b);
  }
  std::reverse(chain.begin(),chain.end());
  const bool legacy=backend==Backend::LegacyHelix;
  if(legacy) impl->chain.push_back({impl->mount,-1,Vec3::Zero(),Vec3::Zero(),0});
  Pose fixed=Pose::Identity();
  int count=0;
  pin::JointIndex parent=0;
  for(int b:chain) {
    const auto placement=transform(m->body_pos+3*b,m->body_quat+4*b);
    fixed=fixed*placement;
    if(legacy) impl->chain.push_back({placement,-1,Vec3::Zero(),Vec3::Zero(),0});
    if(!m->body_jntnum[b]) continue;
    const int j=m->body_jntadr[b];
    const std::string name="joint"+std::to_string(count+1);
    if(count>=6 || m->body_jntnum[b]!=1 || m->jnt_type[j]!=mjJNT_HINGE ||
       j!=mj_name2id(m,mjOBJ_JOINT,name.c_str()) || !m->jnt_limited[j])
      throw std::invalid_argument("Unsupported arm joint "+name);
    const Vec3 anchor=Eigen::Map<const Vec3>(m->jnt_pos+3*j);
    const Vec3 axis=Eigen::Map<const Vec3>(m->jnt_axis+3*j);
    if(legacy) impl->chain.back()={placement,count,axis,anchor,m->qpos0[m->jnt_qposadr[j]]};
    fixed.translate(anchor);
    parent=impl->model.addJoint(parent,pin::JointModelRevoluteUnaligned(axis),
          pin::SE3(fixed.linear(),fixed.translation()),name);
    fixed=Pose::Identity();
    fixed.translate(-anchor);
    lower[count]=m->jnt_range[2*j];
    upper[count]=m->jnt_range[2*j+1];
    impl->offset[count++]=m->qpos0[m->jnt_qposadr[j]];
  }
  if(count!=6) throw std::invalid_argument("Expected six joints");
  impl->site=transform(m->site_pos+3*tcp,m->site_quat+4*tcp);
  impl->tool=fixed*impl->site;
  impl->data=std::make_unique<pin::Data>(impl->model);
}

Pose Kinematics::worldLink0(const State& x) const {return worldBase(x)*impl->mount;}

Vec3 Kinematics::toDeployPosition(const State& x,const Vec3& world) const {
  if(!world.allFinite()) throw std::invalid_argument("Invalid world point");
  Vec3 p=worldLink0(x).inverse()*world;
  p.z()=world.z();
  return p;
}
Vec3 Kinematics::fromDeployPosition(const State& x,const Vec3& p) const {
  const Pose T=worldLink0(x);
  if(!p.allFinite() || std::abs(T(2,2))<1e-6) throw std::invalid_argument("Undefined mixed coordinates");
  Vec3 local=p;
  local.z()=(p.z()-T.translation().z()-T(2,0)*p.x()-T(2,1)*p.y())/T(2,2);
  return T*local;
}

Pose Kinematics::evaluate(const State& x,PoseJac* jac) const {
  if(!impl->chain.empty()) return impl->legacy(x,jac);
  auto& d=*impl->data;
  const Pose mount=worldLink0(x);
  Eigen::VectorXd q=x.tail<6>()-impl->offset;
  const Eigen::Ref<const Eigen::VectorXd> qr(q);
  if(jac) pin::computeJointJacobians(impl->model,d,qr);
  else pin::forwardKinematics(impl->model,d,qr);
  Pose arm=Pose::Identity();
  arm.linear()=d.oMi[6].rotation();
  arm.translation()=d.oMi[6].translation();
  arm=arm*impl->tool;
  const Pose tcp=mount*arm;
  if(jac) {
    jac->setZero();
    jac->topLeftCorner<3,3>().setIdentity();
    const Eigen::AngleAxisd yaw(x[3],Vec3::UnitZ());
    const Vec3 axes[]={Vec3::UnitZ(),yaw*Vec3::UnitY(),
                       yaw*(Eigen::AngleAxisd(x[4],Vec3::UnitY())*Vec3::UnitX())};
    for(int i=0;i<3;++i) {
      jac->block<3,1>(0,3+i)=axes[i].cross(tcp.translation()-x.head<3>());
      jac->block<3,1>(3,3+i)=axes[i];
    }
    // Pinocchio WORLD twists are about the link0 origin. Shift to the TCP first.
    for(int i=0;i<6;++i) {
      const Vec3 omega=d.J.col(i).tail<3>();
      jac->block<3,1>(0,6+i)=mount.linear()*(d.J.col(i).head<3>()+omega.cross(arm.translation()));
      jac->block<3,1>(3,6+i)=mount.linear()*omega;
    }
  }
  return tcp;
}
}
