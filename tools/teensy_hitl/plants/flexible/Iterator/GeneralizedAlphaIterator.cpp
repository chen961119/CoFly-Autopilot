#include "GeneralizedAlphaIterator.h"
namespace tony {
bool Stepper::step(const Input& u,double h,bool verify,int limit){
    require(h>0&&std::isfinite(h),"Invalid interval");
    double af=1/(1+a.rho),am=.5*(3-a.rho)*af,gamma=.5+am-af,beta=am/(h*gamma);
    next=x+h*dx;rate=dx;
    assembly=solve=linear=0;
    if(limit<0)limit=a.limit;
    for(iterations=1;iterations<=limit;iterations++){
        auto start=Clock::now();
        mid=x+af*(next-x);dmid=dx+am*(rate-dx);
        eq.calculate(mid,dmid,u);
        assembly+=ms(start);
        start=Clock::now();
        eq.system.solve(eq.residual,af,beta,delta);
        solve+=ms(start);
        if(verify)linear=std::max(linear,eq.system.error(eq.residual,af,beta,delta));
        if(delta.norm()<a.tolerance){
            x.swap(next);dx.swap(rate);++steps;
            return true;
        }
        next+=delta;
        rate=((next-x)/h-dx)/gamma+dx;
    }
    return false;
}
}
