// SPDX-License-Identifier: Apache-2.0
// Adapted from tlab-uav's BalanceCtrl.cpp (2024-09-16), see ORIGIN.md.
#include "balance.hpp"
#include "quadProgpp/QuadProg++.hh"
#undef solve  // Array.hh aliases solve to lu_solve.
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace guide {
bool BalanceQP::solve(const Composite& body,const FootMatrix& points,const Contacts& contact,
    const Vector3& acceleration,const Vector3& angularAcceleration,
    const Vector3& omega,const Vector3& gravity,FootMatrix& forces) {
  forces.setZero();
  const int count=std::count(contact.begin(),contact.end(),true);
  if(!count || !(body.mass>0) || !std::isfinite(body.mass) || !points.allFinite() ||
     !body.com.allFinite() || !body.inertia.allFinite()) return false;

  Eigen::Matrix<double,6,12> A;
  for(int i=0;i<4;++i) {
    const Vector3 r=points.col(i)-body.com;
    A.block<3,3>(0,3*i).setIdentity();
    A.block<3,3>(3,3*i)<<0,-r.z(),r.y(), r.z(),0,-r.x(), -r.y(),r.x(),0;
  }
  Eigen::Matrix<double,6,1> b,weights;
  b.head<3>()=body.mass*(acceleration-gravity);
  b.tail<3>()=body.inertia*angularAcceleration+omega.cross(body.inertia*omega);
  if(!b.allFinite()) return false;
  weights<<20,20,50,450,450,450;
  // Original alpha W, beta U and change-in-force penalty.
  Eigen::Matrix<double,12,12> H=A.transpose()*weights.asDiagonal()*A;
  for(int i=0;i<12;++i) H(i,i)+=.001*(i%3==2?4.:10.)+.1*3;
  using V12=Eigen::Matrix<double,12,1>;
  const V12 g=-A.transpose()*weights.asDiagonal()*b-.3*Eigen::Map<const V12>(previous_.data());
  if(!H.allFinite() || !g.allFinite()) return false;

  using namespace quadprogpp;
  const int ne=3*(4-count),ni=5*count;
  Matrix<double> G(12,12),CE(0.,12,ne),CI(0.,12,ni);
  Vector<double> g0(12),ce(0.,ne),ci(0.,ni),x(12);
  for(int i=0;i<12;++i) {
    g0[i]=g[i];
    for(int j=0;j<12;++j) G[i][j]=H(i,j);
  }
  constexpr double mu=.4;
  int e=0,k=0;
  for(int i=0;i<4;++i) {
    if(!contact[i]) {
      for(int j=0;j<3;++j) CE[3*i+j][e++]=1;
      continue;
    }
    for(int j=0;j<4;++j) {
      CI[3*i+j/2][k]=j%2?-1.:1.;
      CI[3*i+2][k++]=mu;
    }
    CI[3*i+2][k++]=1;
  }
  try {
    if(!std::isfinite(solve_quadprog(G,g0,CE,ce,CI,ci,x))) return false;
  } catch(const std::logic_error&) {return false;}
    catch(const std::runtime_error&) {return false;}
  FootMatrix trial;
  for(int i=0;i<12;++i) trial.data()[i]=x[i];
  if(!trial.allFinite()) return false;
  for(int i=0;i<4;++i) {
    if(!contact[i]) {trial.col(i).setZero(); continue;}
    const auto f=trial.col(i);
    if(f.z() < -1e-6 || f.head<2>().cwiseAbs().maxCoeff()>mu*f.z()+1e-6) return false;
  }
  previous_=forces=trial;
  return true;
}
}
