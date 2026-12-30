#include "../src/uncertainty_gate.hpp"
#include <Eigen/Eigenvalues>
#include <iostream>
using namespace paper_model;
int main() {
  UncertaintyGate gate;
  const GateMatrix I=GateMatrix::Identity();
  const Residual v=Residual::Unit(0);
  gate.configure(I,1);
  if(gate.evaluate(Residual::Zero(),GateMatrix::Zero()).eta!=0 ||
     gate.evaluate(v,I).eta!=0 || gate.evaluate(v,4*I).eta!=0 ||
     gate.evaluate(v,GateMatrix::Zero()).eta!=1 || gate.evaluate(2*v,I).eta!=.5) return 1;
  double peak=0;
  for(int i=0;i<100;++i) {
    const GateMatrix b=GateMatrix::Random(),c=GateMatrix::Random();
    const GateMatrix sigma=b*b.transpose()+.1*I, a=c*c.transpose();
    const Residual mean=Residual::Random()*3;
    double beta=(i+1)*.02;
    gate.configure(sigma,beta);
    auto g=gate.evaluate(mean,a);
    // Independent symmetric whitening, including cross-axis correlations.
    Eigen::SelfAdjointEigenSolver<GateMatrix> e(sigma);
    const GateMatrix w=e.operatorInverseSqrt();
    const double m=(w*mean).norm();
    const double r=beta*std::sqrt((w*a*w).selfadjointView<Eigen::Lower>().eigenvalues().maxCoeff());
    peak=std::max({peak,std::abs(m-g.magnitude),std::abs(r-g.radius),
                   std::abs(g.eta-std::max(0.,1.-r/m))});
  }
  for(double beta:{-1.,0.,double(NAN),double(INFINITY)}) {
    try {gate.configure(I,beta); return 2;} catch(const std::invalid_argument&) {}
  }
  try {gate.configure(-I,1); return 3;} catch(const std::invalid_argument&) {}
  try {gate.evaluate(v,-I); return 4;} catch(const std::runtime_error&) {}
  try {gate.evaluate(Residual::Constant(NAN),I); return 5;} catch(const std::invalid_argument&) {}
  std::cout<<"100 correlated cases, maximum error "<<peak<<'\n';
  return peak>1e-11;
}
