#include "../src/learned_dynamics.hpp"
using namespace paper_model;
int main() {
  const Response r{.3,0,.1,.4,.2};
  State x=State::LinSpaced(0,.11);
  Input u=Input::LinSpaced(-.3,.3);
  GpPrediction p{};
  p.mean=Residual::LinSpaced(.001,.006);
  const auto nominal=nominal_step(x,u,r);
  if(learned_step(x,u,r,p,{0,0,0})!=nominal) return 1;
  for(double weight:{.25,1.}) {
    const auto y=learned_step(x,u,r,p,{1,1-weight,weight});
    if(y.tail<6>()!=nominal.tail<6>() ||
       (y.head<6>()-nominal.head<6>()-weight*p.mean).norm()>1e-14) return 2;
  }
  for(double bad:{-.1,1.1,double(NAN)}) {
    try {learned_step(x,u,r,p,{1,0,bad}); return 3;}
    catch(const std::invalid_argument&) {}
  }
  return 0;
}
