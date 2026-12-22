#include "multibody_core.hpp"
namespace mb {
void rhs(const Vec& x,const Vec& Finput,const Parameters& P,
         Workspace& W,Vec& dx) {
    compute_terms(x,Finput,P,W);
    dx.resize(2*P.n);
    dx.head(P.n)=W.terms.qdot;
    dx.tail(P.n)=W.terms.wdot;
}
} // namespace mb
