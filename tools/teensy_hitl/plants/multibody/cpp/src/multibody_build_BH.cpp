#include "multibody_core.hpp"
namespace mb {
void build_BH(const Vec& q,const Vec& w,const Parameters& P,Mat& B,Mat& H) {
    // 对应 MATLAB multibody_build_BH.m：根机采用体轴拟速度，关节角为常规坐标。
    Mat3 T10,Dinv;
    euler_zyx(q.segment<3>(3),T10,Dinv);
    B.setIdentity(P.n,P.n);
    B.block<3,3>(0,0)=T10.transpose(); // 体轴线速度 -> NED 位置变化率
    B.block<3,3>(3,3)=Dinv;            // 体轴角速度 -> Euler 角变化率
    H.setZero(P.n,P.n);
    H.block<3,3>(0,0)=skew(w.segment<3>(3));
    H.block<3,3>(3,0)=skew(w.segment<3>(0));
    H.block<3,3>(3,3)=skew(w.segment<3>(3));
}
} // namespace mb
