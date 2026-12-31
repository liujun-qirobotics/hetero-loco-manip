// Feedback adapted from Guide StateBalanceTest.cpp. All vectors in world axes.
#include "guide_stance.hpp"
#include "motion_limits.hpp"
#include <algorithm>
#include <cmath>

namespace guide {
using Rotation=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
using Read3=Eigen::Map<const Vector3>;
Composite composite(const mjModel* m,const mjData* d,int base) {
  Composite body;
  body.mass=m->body_subtreemass[base];
  body.com=Read3(d->subtree_com+3*base);
  for(int i=base;i<m->nbody && m->body_rootid[i]==base;++i) {
    const Eigen::Map<const Rotation> R(d->ximat+9*i);
    const Vector3 r=Read3(d->xipos+3*i)-body.com;
    body.inertia+=R*Read3(m->body_inertia+3*i).asDiagonal()*R.transpose()
      +m->body_mass[i]*(r.squaredNorm()*Matrix3::Identity()-r*r.transpose());
  }
  return body;
}

// Go2 X-Y-Y leg IK, negative knee branch. Keep the foot centres fixed in
// world coordinates and check the model's joint ranges before accepting tilt.
static bool reachable(const Support& s,const std::vector<Joint>& legs,
                      const FootMatrix& feet,const Vector3& origin,const Matrix3& rot) {
  const auto* m=s.model;
  for(int i=0;i<4;++i) {
    auto offset=[&](int k){return Read3(m->body_pos+3*m->jnt_bodyid[legs[3*i+k].id]);};
    const Vector3 p=rot.transpose()*(feet.col(i)-origin)-offset(0);
    const double side=offset(1).y(), upper=-offset(2).z();
    const Vector3 tip=Read3(m->geom_pos+3*s.feet[i]);
    const double lower=tip.norm();
    const double z2=p.y()*p.y()+p.z()*p.z()-side*side;
    if(z2<=0 || upper<=0 || lower<=0) return false;
    const double z=std::sqrt(z2);
    const double c=(z2+p.x()*p.x()-upper*upper-lower*lower)/(2*upper*lower);
    if(std::abs(c)>=1) return false;
    const double bend=-std::acos(c);
    const double q[]={std::atan2(p.y(),-p.z())-std::atan2(side,z),
      std::atan2(-p.x(),z)-std::atan2(lower*std::sin(bend),upper+lower*c),
      bend-std::atan2(-tip.x(),-tip.z())};
    for(int k=0;k<3;++k) {
      const auto* range=m->jnt_range+2*legs[3*i+k].id;
      if(!std::isfinite(q[k]) || q[k]<range[0]+.05 || q[k]>range[1]-.05) return false;
    }
  }
  return true;
}

Legs Stance::update(const Support& s,const mjData* d,const std::vector<Joint>& legs,
                    const Legs& fixed,double dt,const Point& command) {
  const auto* m=s.model;
  report=Report{};
  report.body=composite(m,d,s.base);
  auto fallback=[&](const char* reason) {
    report.mode=reason;
    elapsed_=settle_=0;
    speed_.setZero();
    moving_=leveling_=false;
    pitch_=levelTime_=quiet_=0;
    phase_={};
    wave_=WaveGenerator(.45,.60);
    qp_.reset();
    return fixed;
  };
  if(!s.enabled) return fallback("fixed_stand");
  const Vector3 pos=Read3(d->xpos+3*s.base);
  const Eigen::Map<const Rotation> R(d->xmat+9*s.base);
  const int v=m->jnt_dofadr[m->body_jntadr[s.base]];
  const Vector3 omega=R*Read3(d->qvel+v+3);
  Contacts contacts{};
  FootMatrix points=FootMatrix::Zero();
  int count=0;
  for(int i=0;i<4;++i) {
    const int id=s.contactIndex[i];
    if(id<0 || d->contact[id].efc_address<0) continue;
    contacts[i]=true;
    points.col(i)=Read3(d->contact[id].pos);
    ++count;
  }
  if((!moving_ && count<3) || (!elapsed_ && count!=4)) return fallback("wait_support");
  const double yaw=std::atan2(R(1,0),R(0,0));
  const Matrix3 heading=Eigen::AngleAxisd(yaw,Vector3::UnitZ()).toRotationMatrix();
  FootMatrix feet;
  for(int i=0;i<4;++i) feet.col(i)=Read3(d->geom_xpos+3*s.feet[i]);
  if(!elapsed_) {
    anchor_=pos;
    anchor_.z()=.33;
    desired_=heading;
    nominal_=heading.transpose()*(feet.colwise()-pos);
  }
  const Vector3 vel=Read3(d->qvel+v);
  // A single 500 Hz slew increment must pass even when smaller than stick deadband.
  const double deadband=s.coordinated?1e-6:.015;
  const bool walk=std::any_of(command.begin(),command.end(),
    [deadband](double x){return std::isfinite(x) && std::abs(x)>deadband;});
  const double measured=std::asin(std::clamp(-R(2,0),-1.,1.));
  const bool still=!moving_ && count==4 && elapsed_>=.45 && vel.norm()<.09 && omega.norm()<.35;
  quiet_=still?quiet_+dt:0;
  const double maxPitch=whole_body::guide_magnitude[3],delta=whole_body::slew[3]*dt;
  double goalPitch=0;
  if(!walk && !moving_ && count==4 && std::isfinite(s.pitchTarget))
    goalPitch=quiet_>=.12?std::clamp(s.pitchTarget,-maxPitch,maxPitch):pitch_;
  if(walk && !moving_ && std::abs(measured)>.035) leveling_=true;
  const double next=pitch_+std::clamp(goalPitch-pitch_,-delta,delta);
  auto attitude=[&](double p)->Matrix3 {
    return desired_*Eigen::AngleAxisd(p,Vector3::UnitY()).toRotationMatrix();
  };
  const bool limited=std::abs(next)>std::abs(pitch_) &&
    !reachable(s,legs,feet,anchor_,attitude(next));
  if(!limited) pitch_=next;
  if(pitch_!=0) leveling_=true;
  levelTime_=(pitch_==0 && still && std::abs(measured)<.035 && std::abs(omega.y())<.12)
    ?levelTime_+dt:0;
  if(levelTime_>=.10) leveling_=false;
  report.pitch=pitch_;
  const auto& limit=whole_body::guide_magnitude;
  const double slew[]={.65,.5,1.2};
  for(int i=0;i<3;++i) {
    const double target=!leveling_ && elapsed_>=.45 && std::isfinite(command[i]) &&
      std::abs(command[i])>deadband?std::clamp(command[i],-limit[i],limit[i]):0.;
    speed_[i]+=std::clamp(target-speed_[i],-slew[i]*dt,slew[i]*dt);
  }
  const bool trot=!speed_.isZero(1e-6);
  const Vector3 goal=heading*Vector3(speed_.x(),speed_.y(),0);
  const Vector3 turn(0,0,speed_.z());
  if(trot || moving_) {
    const auto schedule=wave_.update(elapsed_,trot);
    bool swinging=false;
    for(int i=0;i<4;++i) {
      const Phase next=schedule[localLeg(i)];
      if(!next.contact && phase_[i].contact) start_.col(i)=feet.col(i);
      phase_[i]=next;
      swinging|=!next.contact;
    }
    moving_=trot || swinging || count<4;
    // Allow brief touchdown delays. Never continue a gait after prolonged contact loss.
    int loaded=0;
    for(int i=0;i<4;++i) {
      if(!phase_[i].contact) contacts[i]=false;
      else if(contacts[i]) ++loaded;
    }
    settle_=(loaded<2 || (!trot && !swinging && count<4))?settle_+dt:0;
    if(settle_>.10) return fallback("wait_support");
    if(loaded<2) {
      // Planned support during the short gap. A downward torque seats the foot.
      for(int i=0;i<4;++i) if(phase_[i].contact && !contacts[i]) {
        contacts[i]=true;
        points.col(i)=feet.col(i);
        points(2,i)-=m->geom_size[3*s.feet[i]];
      }
    }
    anchor_+=goal*dt;
    for(int k=0;k<2;++k) anchor_[k]=std::clamp(anchor_[k],pos[k]-.05,pos[k]+.05);
    const double ref=std::atan2(desired_(1,0),desired_(0,0))+turn.z()*dt;
    const double diff=std::atan2(std::sin(ref-yaw),std::cos(ref-yaw));
    desired_=Eigen::AngleAxisd(yaw+std::clamp(diff,-.15,.15),Vector3::UnitZ()).toRotationMatrix();
  }
  const Eigen::AngleAxisd error(attitude(pitch_)*R.transpose());
  Vector3 acc=150*(anchor_-pos)+25*(goal-vel);
  if(moving_) acc.head<2>()=70*(anchor_-pos).head<2>()+10*(goal-vel).head<2>();
  acc=acc.cwiseMax(-3.).cwiseMin(3.);
  const Vector3 alpha=(200*error.angle()*error.axis()+30*(turn-omega)).cwiseMax(-30.).cwiseMin(30.);
  if(!qp_.solve(report.body,points,contacts,acc,alpha,omega,Read3(m->opt.gravity),report.forces))
    return fallback("qp_failed");
  elapsed_+=dt;
  const double a=std::min(1.,elapsed_/.45);
  report.blend=a*a*(3-2*a);
  report.solved=true;
  report.moving=moving_;
  report.velocity={speed_[0],speed_[1],speed_[2]};
  report.mode=a<1?"balance_ramp":"balance_stand";
  if(leveling_) report.mode=(walk || goalPitch==0)?"leveling":"pitch_stand";
  if(limited) report.mode="pitch_limit";
  if(moving_) report.mode=trot?"trot":"trot_stop";
  jac_.resize(3*m->nv);
  Eigen::Map<Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor>> J(jac_.data(),3,m->nv);
  Legs out=fixed;
  for(int i=0;i<4;++i) {
    if(moving_ && !contacts[i]) {
      mj_jac(m,d,jac_.data(),nullptr,feet.col(i).data(),m->geom_bodyid[s.feet[i]]);
      Vector3 target=feet.col(i),rate=Vector3::Zero();
      if(!phase_[i].contact) {
        auto point=[](const Vector3& x){return Point{x.x(),x.y(),x.z()};};
        const double f=phase_[i].fraction;
        auto end=touchdown(wave_,point(pos),point(vel),point(goal),point(nominal_.col(i)),
                           yaw,omega.z(),turn.z(),f);
        end[2]=m->geom_size[3*s.feet[i]]; // sphere centre above z=0 floor
        const auto foot=swing(point(start_.col(i)),end,.065,f,wave_.swingTime());
        target=Read3(foot.position.data());
        rate=Read3(foot.velocity.data());
      } else {
        target.z()=m->geom_size[3*s.feet[i]]-.012;
        rate.z()=-.15;
      }
      // Guide StateTrotting Cartesian PD + differential joint PD in world axes.
      const Vector3 dp=target-feet.col(i);
      const Vector3 dv=rate-J*Eigen::Map<const Eigen::VectorXd>(d->qvel,m->nv);
      Matrix3 leg;
      for(int k=0;k<3;++k) leg.col(k)=J.col(legs[3*i+k].v);
      const Vector3 correction=leg.transpose()*(leg*leg.transpose()+.0025*Matrix3::Identity())
        .ldlt().solve(3*dp+2*dv);
      const Vector3 torque=leg.transpose()*(400*dp+10*dv)+correction;
      for(int k=0;k<3;++k) out[3*i+k]=d->qfrc_bias[legs[3*i+k].v]+torque[k];
      continue;
    }
    if(!contacts[i]) continue;
    mj_jac(m,d,jac_.data(),nullptr,points.col(i).data(),m->geom_bodyid[s.feet[i]]);
    for(int j=3*i;j<3*i+3;++j) {
      const int dof=legs[j].v;
      const double torque=d->qfrc_bias[dof]-J.col(dof).dot(report.forces.col(i))-.8*d->qvel[dof];
      out[j]+=report.blend*(torque-fixed[j]);
    }
  }
  return out;
}
}
