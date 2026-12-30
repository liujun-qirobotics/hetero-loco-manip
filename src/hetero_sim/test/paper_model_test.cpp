#include "../src/paper_dynamics.hpp"
#include <iostream>
#include <memory>
#include <random>
#include <vector>

using namespace paper_model;
int main(int argc,char** argv) {
  if(argc!=2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) throw std::runtime_error(error);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData);
  const int mount=mj_name2id(m.get(),mjOBJ_BODY,"Piper");
  if(mount<0) return 4;
  Kinematics kin(m.get());
  Kinematics old(m.get(),Kinematics::Backend::LegacyHelix);
  double native_error=0,frame_error=0,legacy_error=0;
  using Rows=Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor>;
  Rows jp(3,m->nv),jr(3,m->nv);
  State vertical=State::Zero();
  vertical[4]=std::acos(-1.)/2;
  try {kin.fromDeployPosition(vertical,Vec3::Zero()); return 5;}
  catch(const std::invalid_argument&) {}

  const int tcp=mj_name2id(m.get(),mjOBJ_SITE,"grasp_tcp");
  std::mt19937 rng(44);
  std::uniform_real_distribution<double> sample(-1.,1.);
  double fk_error=0,rotation_error=0,jac_error=0;
  for(int trial=0;trial<90;++trial) {
    if(trial==30 || trial==60) {
      m->body_pos[3*mount]=trial==30?-.15:.15;
      kin=Kinematics(m.get());
      old=Kinematics(m.get(),Kinematics::Backend::LegacyHelix);
    }
    State x;
    for(int k=0;k<6;++k) x[k]=sample(rng);
    Eigen::Quaterniond q=Eigen::AngleAxisd(x[3],Vec3::UnitZ())*Eigen::AngleAxisd(x[4],Vec3::UnitY())*
                         Eigen::AngleAxisd(x[5],Vec3::UnitX());
    Eigen::Map<Vec3>(d->qpos)=x.head<3>();
    d->qpos[3]=q.w(); Eigen::Map<Vec3>(d->qpos+4)=q.vec();
    for(int j=0;j<6;++j) {
      x[6+j]=.5*((1+sample(rng))*(kin.upper[j]-kin.lower[j]))+kin.lower[j];
      int id=mj_name2id(m.get(),mjOBJ_JOINT,("joint"+std::to_string(j+1)).c_str());
      d->qpos[m->jnt_qposadr[id]]=x[6+j];
    }
    mj_forward(m.get(),d.get());
    PoseJac J;
    Pose pose=kin.evaluate(x,&J);
    PoseJac old_j;
    auto old_pose=old.evaluate(x,&old_j);
    legacy_error=std::max({legacy_error,(old_j-J).norm(),(old_pose.matrix()-pose.matrix()).norm()});
    const Pose link0=kin.worldLink0(x);
    const Vec3 mixed=kin.toDeployPosition(x,pose.translation());
    const Vec3 local=link0.inverse()*pose.translation();
    frame_error=std::max({frame_error,(link0.translation()-Eigen::Map<Vec3>(d->xpos+3*mount)).norm(),
      (mixed-Vec3(local.x(),local.y(),pose.translation().z())).norm(),
      (kin.fromDeployPosition(x,mixed)-pose.translation()).norm()});
    // MuJoCo's free-joint rotational columns are local angular rates.
    // Map ZYX Euler rates into those columns before comparing all 12 DOFs.
    mj_jacSite(m.get(),d.get(),jp.data(),jr.data(),tcp);
    Eigen::MatrixXd B=Eigen::MatrixXd::Zero(m->nv,12);
    B.topLeftCorner<3,3>().setIdentity();
    const double r=x[5],p=x[4];
    B.block<3,3>(3,3)<<-sin(p),0,1, sin(r)*cos(p),cos(r),0, cos(r)*cos(p),-sin(r),0;
    for(int j=0;j<6;++j) {
      int id=mj_name2id(m.get(),mjOBJ_JOINT,("joint"+std::to_string(j+1)).c_str());
      B(m->jnt_dofadr[id],6+j)=1;
    }
    native_error=std::max({native_error,(jp*B-J.topRows<3>()).norm(),(jr*B-J.bottomRows<3>()).norm()});
    fk_error=std::max(fk_error,(pose.translation()-Eigen::Map<Vec3>(d->site_xpos+3*tcp)).norm());
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> truth(d->site_xmat+9*tcp);
    rotation_error=std::max(rotation_error,Eigen::AngleAxisd(pose.linear()*truth.transpose()).angle());
    for(int i=0;i<12;++i) {
      State plus=x,minus=x; plus[i]+=1e-6; minus[i]-=1e-6;
      auto a=kin.evaluate(plus),b=kin.evaluate(minus);
      Eigen::AngleAxisd axis(a.linear()*b.linear().transpose());
      Eigen::Matrix<double,6,1> numeric;
      numeric<<(a.translation()-b.translation())/2e-6,axis.axis()*(axis.angle()/2e-6);
      jac_error=std::max(jac_error,(numeric-J.col(i)).norm());
    }

  }
  std::cout<<"Maximum FK position/angle, Jacobian column errors: "<<fk_error<<" "<<rotation_error<<" "<<jac_error<<"\n";
  std::cout<<"MuJoCo Jacobian, frame and legacy errors: "<<native_error<<" "<<frame_error<<" "<<legacy_error<<"\n";
  if(!(native_error<1e-10 && frame_error<1e-10 && legacy_error<1e-10)) return 6;
  return fk_error<1e-10 && rotation_error<1e-10 && jac_error<1e-7?0:3;
}
