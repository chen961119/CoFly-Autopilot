#pragma once
#include "../cases/TonyAircraft.h"
namespace tony {
// One block per 6-DOF velocity, beam wrench, or attitude/position pair.
// Removing poses first, then each leaf and its incoming beam creates no new edges.
struct Blocks {
    struct Pivot { int i,m=0,nb[2]{}; };
    int size;
    std::vector<int> index;
    std::vector<B> jac,work,derivative;
    std::vector<Pivot> pivots;
    V rhs;
    explicit Blocks(const TonyAircraft& a);
    B& at(int i,int j){return jac[index[i*size+j]];}
    B& coefficient(int i,int j){return work[index[i*size+j]];}
    void clear(){for(auto& b:jac)b.setZero();}
    void solve(const V& residual,double alpha,double beta,V& delta);
    M full(const TonyAircraft& a,bool dx)const;
    double error(const V& residual,double alpha,double beta,const V& delta)const;
};
}
