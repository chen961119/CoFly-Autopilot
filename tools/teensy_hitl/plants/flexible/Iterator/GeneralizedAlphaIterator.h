#pragma once
#include "../Formula/All_Euler_Lnm.h"
namespace tony {
struct Stepper {
    const TonyAircraft& a;
    Equation eq;
    V x,dx,next,rate,mid,dmid,delta;
    int steps,iterations;
    double assembly,solve,linear;
    explicit Stepper(const TonyAircraft& model):a(model),eq(a),x(a.x0),dx(a.dx0),
        next(a.n),rate(a.n),mid(a.n),dmid(a.n),delta(a.n){reset();}
    void reset(){x=a.x0;dx=a.dx0;steps=0;iterations=0;}
    bool step(const Input& u,double h,bool verify=false,int limit=-1);
};
}
