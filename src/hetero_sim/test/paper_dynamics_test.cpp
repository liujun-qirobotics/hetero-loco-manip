#include "../src/paper_dynamics.hpp"
#include <iostream>
#include <random>

using namespace paper_model;

int main() {
  const Response response{.32,-.12,.08,.41,.21};
  State x=State::Zero();
  x[3]=std::acos(-1.)/2;
  Input u=Input::Zero();
  u[0]=.2;
  u[1]=-.1;
  u[2]=.3;
  u[3]=-.4;
  State expected=x;
  expected[0]=.002;
  expected[1]=.004;
  expected[2]=.08;
  expected[3]+=.006;
  expected[4]=-.02*.12/.41;
  expected[6]=-.008;
  if(!nominal_step(x,u,response).isApprox(expected,1e-12)) return 1;

  std::mt19937 rng(44);
  std::uniform_real_distribution<double> draw(-1.,1.);
  constexpr double eps=1e-6;
  double worst=0;
  for(int trial=0;trial<50;++trial) {
    for(auto& v:x) v=draw(rng);
    for(auto& v:u) v=draw(rng);
    const auto jac=linearize_flow(x,flow(x,u,response),response);
    for(int i=0;i<21;++i) {
      State dx=State::Zero();
      Input du=Input::Zero();
      if(i<12) dx[i]=1;
      else du[i-12]=1;
      State numeric=(nominal_step(x+eps*dx,u+eps*du,response)
                    -nominal_step(x-eps*dx,u-eps*du,response))/(2*eps);
      State analytic=dx+sample_period_s*(jac.state*dx+jac.input*du);
      worst=std::max(worst,(numeric-analytic).norm());
    }
  }
  std::cout<<"Worst discrete derivative column error "<<worst<<"\n";
  return worst<1e-8?0:2;
}
