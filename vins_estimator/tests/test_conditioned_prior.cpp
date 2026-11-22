#include "../src/factor/marginalization_factor.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>

// Third residual depends ONLY on a fixed calibration parameter. This term
// cannot constrain a variable state, but the old prior retains its cost.
class Observation : public ceres::SizedCostFunction<3,1,1,1> {
  bool Evaluate(double const*const* p,double* r,double** j)const override {
    r[0]=p[0][0]+p[2][0];r[1]=p[0][0]+p[1][0]+2*p[2][0]-1;r[2]=p[2][0]-1;
    if(j){
      if(j[0]){j[0][0]=1;j[0][1]=1;j[0][2]=0;}
      if(j[1]){j[1][0]=0;j[1][1]=1;j[1][2]=0;}
      if(j[2]){j[2][0]=1;j[2][1]=2;j[2][2]=1;}
    }return true;
  }
};
struct Result { double cost,gradient,hessian; int dimensions; };
Result run(bool condition, int count, double y) {
  double x=0,c=0;
  std::unique_ptr<MarginalizationInfo> prior;
  std::vector<double*> kept;
  for(int k=0;k<count;++k) {
    std::unique_ptr<MarginalizationInfo> next(new MarginalizationInfo);
    if(prior)next->addResidualBlockInfo(new ResidualBlockInfo(new MarginalizationFactor(prior.get()),nullptr,kept,{}));
    next->addResidualBlockInfo(new ResidualBlockInfo(new Observation,nullptr,{&x,&y,&c},{0}));
    if(condition)next->setParameterBlockConstant(&c);
    next->preMarginalize();next->marginalize();assert(next->valid);
    std::unordered_map<long,double*> shift{{reinterpret_cast<long>(&y),&y},{reinterpret_cast<long>(&c),&c}};
    kept=next->getParameterBlocks(shift);prior=std::move(next);
  }
  MarginalizationFactor factor(prior.get());
  Eigen::VectorXd r(prior->n);
  std::vector<const double*> params(kept.begin(),kept.end());
  factor.Evaluate(params.data(),r.data(),nullptr);
  int col=-1;
  for(size_t i=0;i<kept.size();++i)if(kept[i]==&y)col=prior->keep_block_idx[i]-prior->m;
  assert(col>=0);
  const auto j=prior->linearized_jacobians.col(col);
  return {.5*r.squaredNorm(),j.dot(r),j.squaredNorm(),prior->n};
}
int main() {
  for(int count : {1,10,200})for(double y : {0.,.25,1.,2.}) {
    const auto legacy=run(false,count,y),fixed=run(true,count,y);
    assert(legacy.dimensions==2&&fixed.dimensions==1);
    assert(std::abs(legacy.gradient-fixed.gradient)<1e-6);
    assert(std::abs(legacy.hessian-fixed.hessian)<1e-6);
    assert(std::abs(legacy.cost-fixed.cost-.5*count)<1e-6);
    assert(std::abs(fixed.cost-.25*count*(y-1)*(y-1))<1e-6);
    if(y==1)std::cout<<"observations="<<count<<" legacy_cost="<<legacy.cost
        <<" conditioned_cost="<<fixed.cost<<" active_gradient_and_Hessian_preserved=1\n";
  }
  // An active-state inconsistency is retained, not hidden by conditioning.
  assert(run(true,200,2).cost>49);
  std::cout<<"PASS: constant-only cost removed; genuine state constraints preserved\n";
}
