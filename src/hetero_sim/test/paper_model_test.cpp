#include "../src/paper_dynamics.hpp"
#include <iostream>
#include <memory>
#include <random>

using namespace paper_model;
int main(int argc,char** argv) {
  if(argc!=2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!m) throw std::runtime_error(error);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData);
  Kinematics kin(m.get());
  const int tcp=mj_name2id(m.get(),mjOBJ_SITE,"grasp_tcp");
  std::mt19937 rng(44);
  std::uniform_real_distribution<double> sample(-1.,1.);
  double fk_error=0,rotation_error=0,jac_error=0;
  for(int trial=0;trial<30;++trial) {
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
  return fk_error<1e-10 && rotation_error<1e-10 && jac_error<1e-7?0:3;
}
