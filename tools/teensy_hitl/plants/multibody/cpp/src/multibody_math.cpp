#include "multibody_core.hpp"
namespace mb {
Mat3 skew(const Vec3& a) {
    // skew(a)*b=a×b，与 multibody_skew.m 完全一致。
    Mat3 S;
    S << 0.0, -a.z(), a.y(),
         a.z(), 0.0, -a.x(),
        -a.y(), a.x(), 0.0;
    return S;
}
void euler_zyx(const Vec3& angles, Mat3& T10, Mat3& Dinv) {
    // 与 multibody_euler_zyx.m 同样的被动旋转定义和奇异阈值。
    const double phi=angles(0), theta=angles(1), psi=angles(2);
    const double cp=std::cos(phi), sp=std::sin(phi);
    const double ct=std::cos(theta), st=std::sin(theta);
    const double cy=std::cos(psi), sy=std::sin(psi);
    Mat3 Lx,Ly,Lz;
    Lx << 1,0,0, 0,cp,sp, 0,-sp,cp;
    Ly << ct,0,-st, 0,1,0, st,0,ct;
    Lz << cy,sy,0, -sy,cy,0, 0,0,1;
    T10=(Lx*Ly)*Lz;
    if(std::abs(ct)<1.0e-10) throw std::domain_error("ZYX Euler singularity");
    Dinv << 1,sp*st/ct,cp*st/ct,
            0,cp,-sp,
            0,sp/ct,cp/ct;
}
} // namespace mb
