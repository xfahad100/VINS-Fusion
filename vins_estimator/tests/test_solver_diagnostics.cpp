#include "navbridge/solver_diagnostics.hpp"
#include <cassert>
#include <chrono>
#include <cstring>
#include <iostream>

static double now_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct Linear : ceres::SizedCostFunction<1,1> {
    double coefficient; int *calls;
    Linear(double value, int *count) : coefficient(value), calls(count) {}
    bool Evaluate(double const *const *p, double *r, double **j) const override {
        ++*calls; r[0]=coefficient*p[0][0];
        if (j && j[0]) j[0][0]=coefficient;
        return true;
    }
};
struct Unavailable : ceres::SizedCostFunction<1,1> {
    bool Evaluate(double const *const *, double *, double **) const override { return false; }
};
struct Rosenbrock {
    template<class T> bool operator()(const T *x,T *r) const {
        r[0]=T(10)*(x[1]-x[0]*x[0]); r[1]=T(1)-x[0]; return true;
    }
};
int main() {
    navbridge::SolverDiagnosticSampler off(false),on(true);
    assert(!off.due(1)); assert(!off.due(2000000000));
    assert(on.due(1)); assert(!on.due(1000000000)); assert(on.due(1000000001));
    assert(navbridge::diagnostic_string("a\"b\\c\n")=="\"a\\\"b\\\\c\\u000a\"");
    double x=1,original=x;int calls=0;
    ceres::Problem p;
    navbridge::DiagnosticResidualGroup visual,imu,prior,empty;
    visual.add(p.AddResidualBlock(new Linear(4,&calls),new ceres::HuberLoss(1),&x));
    imu.add(p.AddResidualBlock(new Linear(2,&calls),nullptr,&x));
    prior.add(p.AddResidualBlock(new Linear(3,&calls),nullptr,&x));
    const auto missing=navbridge::diagnostic_residuals(p,empty,false);
    assert(calls==0 && missing.blocks==0 && missing.scalars==0 && !missing.evaluated);
    assert(missing.cost==0 && std::isnan(missing.raw_rms));
    const auto v=navbridge::diagnostic_residuals(p,visual,true);
    const auto i=navbridge::diagnostic_residuals(p,imu,false);
    const auto m=navbridge::diagnostic_residuals(p,prior,false);
    assert(v.evaluated && i.evaluated && m.evaluated);
    assert(v.scalars==1 && v.raw_rms==4 && std::abs(v.cost-3.5)<1e-12);
    assert(std::abs(v.objective_rms-std::sqrt(7))<1e-12);
    assert(i.raw_rms==2 && i.cost==2 && m.raw_rms==3 && m.cost==4.5);
    assert(std::memcmp(&x,&original,sizeof(x))==0);
    double cost=0;assert(p.Evaluate(ceres::Problem::EvaluateOptions(),&cost,nullptr,nullptr,nullptr));
    assert(cost==v.cost+i.cost+m.cost && cost==10);
    ceres::Solver::Summary summary;
    summary.termination_type=ceres::CONVERGENCE; summary.message="converged\nwith quoted \"value\"";
    summary.initial_cost=12;summary.final_cost=cost;summary.num_residuals=3;
    ceres::Solver::Options options;
    navbridge::SolverDiagnosticContext context;context.residual_limit=5;
    std::cout<<navbridge::solver_diagnostic_event(p,visual,imu,prior,options,summary,context,.001,now_s(),now_s)<<'\n';
    assert(std::memcmp(&x,&original,sizeof(x))==0);
    summary.termination_type=ceres::NO_CONVERGENCE;
    summary.message="Maximum solver time reached. Total solver time: 1 >= 0.1.";
    assert(navbridge::diagnostic_limit(summary,true)==1 && navbridge::diagnostic_limit(summary,false)==0);
    summary.message="Maximum number of iterations reached. Number of iterations: 8.";
    assert(navbridge::diagnostic_limit(summary,false)==1 && navbridge::diagnostic_limit(summary,true)==0);
    summary.message="unrecognized Ceres version message";
    assert(navbridge::diagnostic_limit(summary,true)==-1 && navbridge::diagnostic_limit(summary,false)==-1);
    std::cout<<navbridge::solver_diagnostic_event(p,visual,imu,empty,options,summary,context,.001,now_s(),now_s)<<'\n';
    ceres::Problem bad;navbridge::DiagnosticResidualGroup unavailable;
    unavailable.add(bad.AddResidualBlock(new Unavailable,nullptr,&x));
    const auto invalid=navbridge::diagnostic_residuals(bad,unavailable,false);
    assert(!invalid.evaluated && std::isnan(invalid.cost));
    std::cout<<navbridge::solver_diagnostic_event(bad,empty,unavailable,empty,options,summary,context,.001,now_s(),now_s)<<'\n';
    for (bool timed : {false,true}) {
        double pose[]={-1.2,1};ceres::Problem actual;
        navbridge::DiagnosticResidualGroup group;
        group.add(actual.AddResidualBlock(new ceres::AutoDiffCostFunction<Rosenbrock,2,2>(new Rosenbrock),nullptr,pose));
        ceres::Solver::Options limit;
        limit.linear_solver_type=ceres::DENSE_QR;
        limit.max_num_iterations=timed?100:1;limit.max_solver_time_in_seconds=timed?1e-12:1;
        ceres::Solver::Summary result;ceres::Solve(limit,&actual,&result);
        assert(result.termination_type==ceres::NO_CONVERGENCE);
        assert(navbridge::diagnostic_limit(result,timed)==1);
        std::cout<<navbridge::solver_diagnostic_event(actual,group,empty,empty,limit,result,context,.001,now_s(),now_s)<<'\n';
    }
    std::cout<<"diagnostic helper tests PASS\n";
}
