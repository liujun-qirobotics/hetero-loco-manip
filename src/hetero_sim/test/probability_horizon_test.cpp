#include "../src/rollout_snapshot.hpp"
#include <iostream>
using namespace paper_model;
int main() {
  double peak=0;
  for(double prior:{.1,.7}) for(double rho:{0.,.03,prior,.81,1.})
    for(double lambda:{.0001,.5,.95,.999999}) {
      const auto path=forecast_rho(rho,prior,lambda);
      if(path[0]!=rho) return 1;
      for(size_t i=0;i<path.size();++i) {
        double ref=prior+std::pow(lambda,i)*(rho-prior);
        peak=std::max(peak,std::abs(path[i]-ref));
        if(!(path[i]>=0 && path[i]<=1)) return 2;
        if(i && std::abs(path[i]-prior)>std::abs(path[i-1]-prior)) return 3;
      }
    }
  for(double bad:{-.1,0.,1.,1.1,double(NAN)}) {
    try {forecast_rho(.2,.1,bad); return 4;} catch(const std::invalid_argument&) {}
    try {forecast_rho(.2,bad,.9); return 5;} catch(const std::invalid_argument&) {}
  }
  try {forecast_rho(1.1,.1,.9); return 6;} catch(const std::invalid_argument&) {}
  std::cout<<"40 horizons, maximum error "<<peak<<'\n';
  return peak>1e-14;
}
