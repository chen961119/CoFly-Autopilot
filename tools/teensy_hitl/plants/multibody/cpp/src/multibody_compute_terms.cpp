#include "multibody_core.hpp"
#include <Eigen/Cholesky>
namespace mb {
void compute_terms(const Vec& x,const Vec& Finput,const Parameters& P,Workspace& W) {
    // 与 multibody_compute_terms.m 按完全相同的数学顺序组装。
    require(x.size()==2*P.n, "x must have length 2*n");
    require(Finput.size()==6*P.N, "Finput must have length 6*N");
    require(x.allFinite() && Finput.allFinite(), "Nonfinite state/force input");
    const Vec q=x.head(P.n);
    const Vec w=x.tail(P.n);
    Terms& T=W.terms;
    velocity_mapping(q,w,P,T.maps);
    build_BH(q,w,P,T.B,T.H);
    T.qdot.noalias()=T.B*w;
    mass_terms(T.maps,w,P,T.M,T.Mdot,T.Tq);
    spring_gradient(q,P,T.Vs_q,T.Vs);
    gravity_forces(T.maps.T_abs,P,T.Fg);
    T.Fb=Finput+T.Fg;
    T.Q.noalias()=T.maps.A.transpose()*T.Fb;
    // M*wdot=Q - Mdot*w - H*M*w + B'*(Tq-Vs_q)
    T.rhs=T.Q-T.Mdot*w-T.H*(T.M*w)+T.B.transpose()*(T.Tq-T.Vs_q);
    // 与 MATLAB M\rhs 对应的方程求解。对合法质量矩阵先用 Cholesky。
    // 对 SPD 失效显式报错，不把无效质量矩阵的结果静默返回。
    Eigen::LLT<Mat> solver(T.M);
    if(solver.info()!=Eigen::Success)
        throw std::runtime_error("Mass matrix LLT failed: M must be symmetric positive definite");
    T.wdot=solver.solve(T.rhs);
    if(solver.info()!=Eigen::Success || !T.wdot.allFinite())
        throw std::runtime_error("Mass matrix linear system solve failed");
}
} // namespace mb
