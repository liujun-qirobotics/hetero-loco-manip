#pragma once
#include "go2_policy.hpp"

using Vec = Eigen::Vector3d;
constexpr std::array<const char*,4> legs{"FL","FR","RL","RR"};

inline int lookup(mjModel* m, mjtObj type, const std::string& name) {
  int i = mj_name2id(m,type,name.c_str());
  if (i < 0) throw std::runtime_error("Missing model element " + name);
  return i;
}
inline Joint joint(mjModel* m,const std::string& actuator) {
  int a=lookup(m,mjOBJ_ACTUATOR,actuator), j=m->actuator_trnid[2*a];
  return {a,m->jnt_qposadr[j],m->jnt_dofadr[j],j};
}
inline double ramp(double t) {
  double s=std::clamp(t,0.,1.);
  return s*s*(3-2*s);
}


// Blend from the current policy torques into anchored foot impedance.
inline double support(mjModel* m,mjData* d,int base,const std::array<int,4>& feet,
    const std::vector<Joint>& joints,const std::array<Vec,4>& anchors,
    const Vec& origin,const Vec& pos,const Mat& rot,const Mat& desired,double weight) {
  std::vector<double> jac(3*m->nv);
  Eigen::Map<Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor>> J(jac.data(),3,m->nv);
  double slip=0;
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
      d->ctrl[j.actuator]=(1-weight)*d->ctrl[j.actuator]+weight*(tau[l]+d->qfrc_bias[j.v]);
    }
    slip=std::max(slip,(foot-anchors[k]).head<2>().norm());
  }
  return slip;
}
