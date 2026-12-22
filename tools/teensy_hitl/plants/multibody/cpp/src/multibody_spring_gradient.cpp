#include "multibody_core.hpp"
namespace mb {
void spring_gradient(const Vec& q,const Parameters& P,Vec& Vs_q,double& Vs) {
    // 活动轴按 active_axis 取完整候选机械轴刚度；锁止轴不参与动力学。
    Vs_q.setZero(P.n);
    Vs=0.0;
    for(int a=0;a<P.m;++a) {
        const int axis=P.active_axis[a];
        const double dtheta=q(6+a)-P.eta0_full(axis);
        const double k=P.k_full(axis);
        Vs_q(6+a)=k*dtheta;
        Vs+=0.5*k*dtheta*dtheta;
    }
}
} // namespace mb
