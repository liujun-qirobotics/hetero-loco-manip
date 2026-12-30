#include "../src/learnability.hpp"
#include <Eigen/LU>
#include <iostream>
using namespace paper_model;

int main() {
  constexpr double prior=.1;
  GpInnovation sample{};
  sample.s0=Cov6::Identity();
  sample.s1=12*sample.s0;
  sample.error.setZero();
  auto zero=infer_learnability(sample,prior);
  if(std::abs(zero.rho-1./(1+9*1728))>1e-15) return 1;
  auto prev=zero;
  for(double v:{1.,3.,5.,8.,11.,1000.}) {
    sample.error[0]=v;
    auto p=infer_learnability(sample,prior);
    if(!(p.log_odds>prev.log_odds) || p.rho<prev.rho || p.gamma>prev.gamma || std::abs(p.gamma+p.rho-1)>1e-15) return 2;
    if(v==11 && !(p.gamma>0 && p.gamma<1e-16)) return 3;
    prev=p;
  }
  if(prev.rho!=1 || prev.gamma!=0) return 4;
  sample.s0=(1e12+1)*Cov6::Identity();
  sample.s1=(1e12+12)*Cov6::Identity();
  sample.error.setConstant(1e6);
  if(std::abs(infer_learnability(sample,prior).rho-prior)>1e-10) return 5;
  double peak=0;
  for(int i=0;i<128;++i) {
    Cov6 b=Cov6::Random(),c=Cov6::Random();
    Cov6 sigma=b*b.transpose()+.5*Cov6::Identity();
    Cov6 a=c*c.transpose();
    sample.s0=a+sigma;
    sample.s1=a+12*sigma;
    sample.error=Residual::Random()*6;
    // Independent reference: direct Gaussian densities on moderate inputs.
    auto density=[&](const Cov6& s) {
      return std::exp(-.5*sample.error.dot(s.partialPivLu().solve(sample.error)))
             /std::sqrt(s.determinant());
    };
    double r=(1-prior)*density(sample.s0),w=prior*density(sample.s1);
    auto p=infer_learnability(sample,prior);
    peak=std::max({peak,std::abs(p.rho-w/(r+w)),std::abs(p.gamma-r/(r+w))});
    if(peak>1e-12) return 6;
  }
  auto reject=[&](double p) {
    try {infer_learnability(sample,p);}
    catch(const std::invalid_argument&) {return;}
    throw std::runtime_error("Expected invalid sample rejection");
  };
  reject(0); reject(1); reject(NAN);
  sample.s1(0,1)+=1;
  reject(prior);
  sample.s1=-Cov6::Identity();
  reject(prior);
  sample.s1=Cov6::Identity();
  sample.error[3]=NAN;
  reject(prior);
  std::cout<<"128 joint density comparisons, max probability error "<<peak<<'\n';
}
