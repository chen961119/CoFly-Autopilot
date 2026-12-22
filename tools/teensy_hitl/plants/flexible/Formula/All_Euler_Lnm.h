#pragma once
#include "../FiniteElement/Projection.h"
#include "../Solver/BlockLU.h"
namespace tony {
struct Equation {
    const TonyAircraft& a;
    Projection projection;
    Blocks system;
    V residual;
    M loads;
    explicit Equation(const TonyAircraft& model):a(model),projection(a),system(a),residual(a.n),loads(6*a.ng,4){}
    void calculate(const V& x,const V& dx,const Input& input);
    void node(int i,const V& x,const V& dx,const Input& input);
    void edge(int i,const V& x,const V& dx,const Input& input);
    void observe(const V& x,const Input& input,double* out,bool wire)const;
};
}
