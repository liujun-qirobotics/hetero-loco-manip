#include "../src/residual_gp.hpp"
#include <fstream>
#include <sstream>
#include <iostream>

using namespace paper_model;

int main(int argc,char** argv) {
  if(argc!=2 && argc!=3) return 1;
  LearningScales scales(argv[1]);
  FourierMap map;
  ResidualGp gp(scales,12,Parameters::Zero(),ResidualGp::prior(scales,4));
  double peak[3]{};
  int count=0,columns=0;
  auto check=[&](const LearningInput& s,bool full) {
    const auto partial=gp.linearize_features(s);
    if(!partial.phi.isApprox(gp.predict(s).phi,1e-13) || !partial.dx.allFinite() ||
       !partial.du.allFinite()) throw std::runtime_error("GP feature mismatch");
    Eigen::MatrixXd jac;
    if(full) {
      jac=map.jacobian(s,scales);
      if(!jac.allFinite() || !partial.dx.isApprox(jac.leftCols(12),1e-14) ||
         !partial.du.isApprox(jac.rightCols(9),1e-14))
        throw std::runtime_error("Decision Jacobian block mismatch");
    }
    for(int j=0;j<s.size();++j) {
      const int group=j<12?0:(j<459?1:2);
      if(!full && group==1) continue;
      LearningInput plus=s,minus=s;
      // Perturb an original coordinate before applying the deployed scaling.
      const double h=2e-6/std::max(1.,scales.gain[j]);
      plus[j]+=h;
      minus[j]-=h;
      const FourierMap::Features fd=(map(scales.normalize(plus))-map(scales.normalize(minus)))/(2*h);
      FourierMap::Features analytic;
      if(group==0) analytic=partial.dx.col(j);
      else if(group==1) analytic=jac.col(j);
      else analytic=partial.du.col(j-459);
      double err=(fd-analytic).cwiseAbs().maxCoeff();
      if(!fd.allFinite() || err>1e-8) throw std::runtime_error("RFF difference at column "+std::to_string(j));
      peak[group]=std::max(peak[group],err);
      ++columns;
    }
    ++count;
  };
  if(argc==2) {
    check(scales.center,true);
    check(LearningInput::Zero(),true);
    for(int i=0;i<14;++i) check(scales.center+LearningInput::Random(),true);
    try {gp.linearize_features(LearningInput::Constant(NAN)); return 2;}
    catch(const std::invalid_argument&) {}
  } else {
    std::ifstream file(argv[2]);
    std::string line,field;
    std::getline(file,line);
    while(std::getline(file,line)) {
      std::istringstream row(line);
      LearningInput s;
      std::getline(row,field,',');
      if(std::stoi(field)!=510+10*count) return 3;
      std::getline(row,field,',');
      for(int j=0;j<s.size();++j) {
        if(!std::getline(row,field,',')) return 4;
        s[j]=std::stod(field);
      }
      check(s,count%50==0 || count==748);
    }
    if(count!=749) return 5;
  }
  std::cout<<count<<" samples, "<<columns<<" columns, max absolute error x/o/u "
           <<peak[0]<<" / "<<peak[1]<<" / "<<peak[2]<<'\n';
}
