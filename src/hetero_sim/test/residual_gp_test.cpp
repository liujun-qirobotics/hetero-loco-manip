#include "../src/learnability.hpp"
#include <fstream>
#include <iostream>
#include <sstream>

using namespace paper_model;

int main(int argc,char** argv) {
  if(argc<2 || argc>4) return 1;
  std::ofstream log;
  if(argc==4) {
    log.exceptions(std::ios::badbit|std::ios::failbit);
    log.open(argv[3]);
    log.precision(17);
    log<<"start_tick,end_tick,nis0,nis1,log_odds,rho,gamma\n";
  }
  LearningScales scales(argv[1]);
  constexpr double kappa=12, ratio=4; // test fixtures only
  auto p=ResidualGp::prior(scales,ratio);
  ResidualGp initial(scales,kappa,Parameters::Zero(),p);
  Parameters theta=Parameters::LinSpaced(-.002,.003);
  // Nonseparable SPD covariance to expose misplaced or omitted blocks.
  Eigen::MatrixXd factor=Eigen::MatrixXd::Random(parameter_count,13)*.0003;
  p+=factor*factor.transpose();
  ResidualGp gp(scales,kappa,theta,p);
  FourierMap map;
  double peak=0;
  int count=0, high=0;
  double gamma_sum=0;
  auto check=[&](const LearningInput& s,const Residual& d) {
    const auto phi=map(scales.normalize(s));
    Eigen::MatrixXd h=Eigen::MatrixXd::Zero(6,parameter_count);
    for(int j=0;j<6;++j) h.block(j,j*64,1,64)=phi.transpose();
    const Eigen::MatrixXd cross=p*h.transpose();
    const Cov6 a=h*cross;
    const Residual mean=h*theta;
    auto result=gp.innovation(s,d);
    const auto score=infer_learnability(initial.innovation(s,d),.1);
    if(argc==4) log<<510+10*count<<','<<520+10*count<<','<<score.nis0<<','<<score.nis1
                   <<','<<score.log_odds<<','<<score.rho<<','<<score.gamma<<'\n';
    high+=score.rho>.5;
    gamma_sum+=score.gamma;
    auto cold=initial.predict(s);
    auto again=gp.predict(s);
    auto compare=[&](const auto& left,const auto& right) {
      const double e=(left-right).cwiseAbs().maxCoeff();
      if(!std::isfinite(e) || e>1e-12) throw std::runtime_error("GP reference mismatch");
      peak=std::max(peak,e);
    };
    compare(cold.mean,Residual::Zero());
    compare(cold.epistemic,ratio*phi.squaredNorm()*scales.sigma0);
    compare(again.mean,mean);
    compare(again.epistemic,a);
    compare(result.prediction.mean,mean);
    compare(result.prediction.epistemic,a);
    compare(result.pht,cross);
    compare(result.error,d-mean);
    compare(result.s0,a+scales.sigma0);
    compare(result.s1,a+kappa*scales.sigma0);
    if(result.s0.llt().info()!=Eigen::Success || result.s1.llt().info()!=Eigen::Success)
      throw std::runtime_error("Innovation covariance not SPD");
    ++count;
  };
  if(argc==2) {
    for(int i=0;i<32;++i) check(scales.center+LearningInput::Random(),Residual::Random());
  } else {
    std::ifstream in(argv[2]);
    std::string line,field;
    std::getline(in,line);
    while(std::getline(in,line)) {
      std::istringstream row(line);
      Eigen::VectorXd data(500);
      for(int i=0;i<500;++i) {
        if(!std::getline(row,field,',')) return 2;
        data[i]=std::stod(field);
      }
      if(data[0]!=510+10*count || data[1]!=data[0]+10 || !data.allFinite()) return 3;
      check(data.segment<468>(2),data.tail<6>());
    }
    if(count!=749) return 4;
  }
  if(argc==4) log.close();
  if(argc>=3) std::cout<<"Frozen zero-mean diagnostic (prior=.1, kappa=12, ratio=4): "
                       <<high<<"/"<<count<<" rho>0.5, mean gamma "<<gamma_sum/count<<'\n';
  auto reject=[](auto f) {
    try { f(); } catch(const std::invalid_argument&) {return;}
    throw std::runtime_error("Expected rejection");
  };
  reject([&]{ResidualGp bad(scales,1,theta,p);});
  reject([&]{ResidualGp bad(scales,kappa,theta,Eigen::MatrixXd::Identity(64,64));});
  p(0,0)=-1;
  reject([&]{ResidualGp bad(scales,kappa,theta,p);});
  reject([&]{gp.predict(LearningInput::Constant(NAN));});
  reject([&]{gp.innovation(scales.center,Residual::Constant(INFINITY));});
  std::cout<<count<<" samples, maximum absolute discrepancy "<<peak<<'\n';
}
