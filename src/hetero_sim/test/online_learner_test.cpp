#include "../src/online_learner.hpp"
#include <Eigen/LU>
#include <fstream>
#include <iostream>
#include <sstream>
using namespace paper_model;

void require(bool ok) {
  if(!ok) throw std::runtime_error("Recursive GP check failed");
}
int main(int argc,char** argv) {
  if(argc!=2 && argc!=4 && argc!=5) return 1;
  LearningScales scales(argv[1]);
  auto p=ResidualGp::prior(scales,4);
  Parameters theta=Parameters::Zero();
  if(argc>=4) {
    if(argc==5) scales.sigma0*=std::stoi(argv[4]);
    OnlineLearner learner(ResidualGp(scales,12,theta,p),.1);
    std::ifstream file(argv[2]);
    std::ofstream out;
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.open(argv[3]);
    out.precision(17);
    out<<"start_tick,rho,gamma,theta_norm,trace_p";
    for(int j=0;j<6;++j) out<<",d"<<j<<",e"<<j;
    out<<'\n';
    int n=0,high=0;
    double sum=0;
    std::string line,field;
    std::getline(file,line);
    while(std::getline(file,line)) {
      std::istringstream row(line);
      Eigen::VectorXd data(500);
      for(int j=0;j<500;++j) {
        require(bool(std::getline(row,field,',')));
        data[j]=std::stod(field);
      }
      require(data.allFinite() && data[0]==510+n*10 && data[1]==data[0]+10);
      const auto step=learner.update(data.segment<468>(2),data.tail<6>());
      const auto& cov=learner.covariance();
      require(cov.isApprox(cov.transpose()) && cov.llt().info()==Eigen::Success);
      high+=step.probability.rho>.5;
      sum+=step.probability.gamma;
      out<<data[0]<<','<<step.probability.rho<<','<<step.probability.gamma
         <<','<<learner.mean().norm()<<','<<cov.trace();
      for(int j=0;j<6;++j) out<<','<<data[494+j]<<','<<step.innovation[j];
      out<<'\n';
      ++n;
    }
    out.close();
    require(n==749 && learner.mean().norm()>0 && learner.covariance().trace()<p.trace());
    std::cout<<"Recursive: "<<high<<"/"<<n<<" rho>0.5, mean gamma "<<sum/n
             <<", trace ratio "<<learner.covariance().trace()/p.trace()<<'\n';
    return 0;
  }
  Eigen::MatrixXd f=Eigen::MatrixXd::Random(parameter_count,9)*.0001;
  p+=f*f.transpose();
  OnlineLearner learner(ResidualGp(scales,12,theta,p),.1);
  FourierMap map;
  double peak=0;
  for(int i=0;i<32;++i) {
    LearningInput s=scales.center+LearningInput::Random();
    Residual d=Residual::Random()*.001;
    const auto phi=map(scales.normalize(s));
    Eigen::MatrixXd h=Eigen::MatrixXd::Zero(6,parameter_count);
    for(int j=0;j<6;++j) h.block(j,j*64,1,64)=phi.transpose();
    const auto step=learner.update(s,d);
    double g=step.probability.gamma;
    const Eigen::MatrixXd cross=p*h.transpose();
    const Eigen::MatrixXd b=scales.sigma0+g*h*cross;
    const Eigen::MatrixXd k=g*cross*b.inverse();
    const Residual e=d-h*theta;
    theta+=k*e;
    p-=k*cross.transpose();
    peak=std::max({peak,(k-step.gain).cwiseAbs().maxCoeff(),
      (theta-learner.mean()).cwiseAbs().maxCoeff(),(p-learner.covariance()).cwiseAbs().maxCoeff(),
      (e-step.innovation).cwiseAbs().maxCoeff()});
    require(peak<1e-12 && learner.covariance().llt().info()==Eigen::Success);
  }
  const auto before=learner.covariance();
  const auto weights=learner.mean();
  auto rejected=learner.update(scales.center,Residual::Constant(100));
  require(rejected.probability.gamma==0 && rejected.gain.isZero());
  try { learner.update(scales.center,Residual::Constant(NAN)); return 2; }
  catch(const std::invalid_argument&) {}
  require(before==learner.covariance() && weights==learner.mean());
  std::cout<<"32 recursive dense checks, max difference "<<peak<<'\n';
}
