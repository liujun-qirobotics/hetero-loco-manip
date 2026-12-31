#pragma once
#include "whole_body_mpc.hpp"
#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/cost/StateCost.h>

namespace whole_body {
using namespace ocs2;
using Arm=paper_model::Arm;
using Vec=paper_model::Vec3;

// Solver clones share a reference updated only between synchronous solves.
struct Reference {
  Pose goal=Pose::Identity();
  Preview future;
  Eigen::Vector3d position(double time) const {
    const long index=std::lround(time/dt);
    if(index<=0 || future.empty()) return goal.translation();
    return future[std::min<size_t>(index,future.size())-1];
  }
  bool park=false;
  bool guided=false;
  double pitch=0;
  Vec parking=Vec::Zero();
  Arm posture=Arm::Zero();
};

struct PoseCost {
  Kin kin;
  std::shared_ptr<const Reference> ref;
  double scale=.13;  // equivalent TCP lever arm, m/rad
  ScalarFunctionQuadraticApproximation evaluate(const vector_t& z,bool derivatives,double time=0) const {
    auto a=ScalarFunctionQuadraticApproximation::Zero(16,0);
    paper_model::PoseJac J;
    Pose p=kin.evaluate(z.tail<12>(),derivatives?&J:nullptr);
    const Eigen::AngleAxisd angle(p.linear()*ref->goal.linear().transpose());
    Vec phi=angle.axis()*angle.angle();
    Arm e;
    e<<p.translation()-ref->position(time),scale*phi;
    a.f=.5*e.squaredNorm();
    if(derivatives) {
      Eigen::Matrix3d skew;
      skew<<0,-phi.z(),phi.y(),phi.z(),0,-phi.x(),-phi.y(),phi.x(),0;
      double t=angle.angle();
      double c=t<1e-4?1./12.:(1-.5*t/std::tan(.5*t))/(t*t);
      J.bottomRows<3>()=(scale*(Eigen::Matrix3d::Identity()-.5*skew+c*skew*skew)*J.bottomRows<3>()).eval();
      a.dfdx.tail<12>()=J.transpose()*e;
      a.dfdxx.bottomRightCorner<12,12>()=J.transpose()*J;
    }
    if(ref->guided) {
      const double e=z[8]-ref->pitch;
      a.f+=.5*e*e;
      if(derivatives) {a.dfdx[8]+=e; a.dfdxx(8,8)+=1;}
    }
    if(ref->park) {
      // Add world XY and shortest-angle yaw to both stage and terminal costs.
      Vec d(z[4]-ref->parking.x(),z[5]-ref->parking.y(),
            std::remainder(z[7]-ref->parking.z(),2*std::acos(-1.)));
      const Vec weight(8.,8.,.65);
      a.f+=.5*d.dot(weight.cwiseProduct(d));
      if(derivatives) {
        constexpr int index[]={4,5,7};
        for(int i=0;i<3;++i) {
          a.dfdx[index[i]]+=weight[i]*d[i];
          a.dfdxx(index[i],index[i])+=weight[i];
        }
      }
    }
    return a;
  }
};

class Terminal final : public StateCost {
  PoseCost tcp;
 public:
  explicit Terminal(PoseCost c):tcp(std::move(c)) {}
  Terminal* clone() const override {return new Terminal(*this);}
  double getValue(double time,const vector_t& z,const TargetTrajectories&,const PreComputation&) const override {
    return .15*tcp.evaluate(z,false,time).f;
  }
  ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      double time,const vector_t& z,const TargetTrajectories&,const PreComputation&) const override {
    auto a=tcp.evaluate(z,true,time);
    a.f*=.15; a.dfdx*=.15; a.dfdxx*=.15;
    return a;
  }
};

class Stage final : public StateInputCost {
  PoseCost tcp;
  Input effort;
  Memory delta;
 public:
  Stage(PoseCost c,Mode mode):tcp(std::move(c)) {
    effort<<.001,.002,.004,.0008,.001,.001,.001,.001,.001,.001;
    delta<<.01,.01,.01,.012;
    // Disabled inputs do not enter the flow. A strictly positive diagonal
    // makes their unique optimum zero without redundant QP equalities.
    if(mode==Mode::Walk) {effort[3]=1;delta[3]=0;}
    else {
      effort.head<3>().setOnes();
      effort.tail<6>().setConstant(.012);
      delta.head<3>().setZero();
      delta[3]=1.5;
    }
  }
  Stage* clone() const override {return new Stage(*this);}
  ScalarFunctionQuadraticApproximation evaluate(const vector_t& z,const vector_t& u,bool derivatives,double time=0) const {
    auto p=tcp.evaluate(z,derivatives,time);
    const double posture_weight=tcp.ref->guided?.005:.00015;
    const Arm q=z.tail<6>()-tcp.ref->posture;
    const Memory diff=u.head<4>()-z.head<4>();
    auto a=ScalarFunctionQuadraticApproximation::Zero(16,10);
    a.f=p.f+.5*(posture_weight*q.squaredNorm()+u.dot(effort.cwiseProduct(u))+
                diff.dot(delta.cwiseProduct(diff)));
    if(derivatives) {
      a.dfdx=p.dfdx;
      a.dfdxx=p.dfdxx;
      a.dfdx.tail<6>()+=posture_weight*q;
      a.dfdxx.diagonal().tail<6>().array()+=posture_weight;
      a.dfdu=effort.cwiseProduct(u);
      a.dfduu.diagonal()=effort;
      a.dfdx.head<4>()-=delta.cwiseProduct(diff);
      a.dfdu.head<4>()+=delta.cwiseProduct(diff);
      a.dfdxx.diagonal().head<4>()+=delta;
      a.dfduu.diagonal().head<4>()+=delta;
      a.dfdux.diagonal().head<4>()=-delta;
    }
    return a;
  }
  double getValue(double time,const vector_t& z,const vector_t& u,const TargetTrajectories&,const PreComputation&) const override {
    return evaluate(z,u,false,time).f;
  }
  ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      double time,const vector_t& z,const vector_t& u,const TargetTrajectories&,const PreComputation&) const override {
    return evaluate(z,u,true,time);
  }
};
}
