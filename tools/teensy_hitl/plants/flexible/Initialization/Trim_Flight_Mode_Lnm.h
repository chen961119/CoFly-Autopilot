#pragma once
#include "../Formula/All_Euler_Lnm.h"
namespace tony {
// Straight flight only. Eliminate dependent poses via StrainTvr on the beam tree.
struct Trim {
    const TonyAircraft& a;
    Input u;
    Equation eq;
    V state,rate;
    double residual;
    explicit Trim(const TonyAircraft& a):a(a),u(a),eq(a),state(V::Zero(a.n)),rate(state){}
    void recover(const V& unknown);
    V balance(const V& unknown);
    int solve();
};
}
