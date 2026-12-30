#pragma once
#include "transition_contract.hpp"
#include <Eigen/Geometry>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <string>
#include <vector>

namespace paper_model {
using Pose=Eigen::Isometry3d;
using Vec3=Eigen::Vector3d;
using PoseJac=Eigen::Matrix<double,6,12>;
using Arm=Eigen::Matrix<double,6,1>;

inline Pose transform(const double* pos,const double* quat) {
  Pose T=Pose::Identity();
  T.translation()=Eigen::Map<const Vec3>(pos);
  T.linear()=Eigen::Quaterniond(quat[0],quat[1],quat[2],quat[3]).toRotationMatrix();
  return T;
}

// Copy only the fixed transforms, joint axes/anchors and bounds from the
// compiled MJCF. Candidate-state FK never moves the simulated robot.
class Kinematics {
  struct Link { Pose fixed; int joint; Vec3 axis,anchor; double zero; };
  std::vector<Link> chain;
  Pose site;
 public:
  Arm lower,upper;
  explicit Kinematics(const mjModel* m) {
    int tcp=mj_name2id(m,mjOBJ_SITE,"grasp_tcp"),base=mj_name2id(m,mjOBJ_BODY,"base_link");
    if(tcp<0 || base<0) throw std::invalid_argument("Missing base or TCP");
    site=transform(m->site_pos+3*tcp,m->site_quat+4*tcp);
    int count=0;
    for(int b=m->site_bodyid[tcp];b!=base;b=m->body_parentid[b]) {
      if(!b) throw std::invalid_argument("TCP is not on the base subtree");
      Link link{transform(m->body_pos+3*b,m->body_quat+4*b),-1,Vec3::Zero(),Vec3::Zero(),0.};
      if(m->body_jntnum[b]) {
        int j=m->body_jntadr[b];
        int i=5-count++;
        if(i<0 || m->body_jntnum[b]!=1 || m->jnt_type[j]!=mjJNT_HINGE ||
           j!=mj_name2id(m,mjOBJ_JOINT,("joint"+std::to_string(i+1)).c_str()))
          throw std::invalid_argument("Unsupported arm chain");
        link.joint=i; link.anchor=Eigen::Map<const Vec3>(m->jnt_pos+3*j);
        link.axis=Eigen::Map<const Vec3>(m->jnt_axis+3*j); link.zero=m->qpos0[m->jnt_qposadr[j]];
        lower[i]=m->jnt_range[2*j]; upper[i]=m->jnt_range[2*j+1];
      }
      chain.push_back(link);
    }
    if(count!=6) throw std::invalid_argument("Expected six arm joints");
    std::reverse(chain.begin(),chain.end());
  }

  Pose evaluate(const State& x,PoseJac* jac=nullptr) const {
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
};
}
