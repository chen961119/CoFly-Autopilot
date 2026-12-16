#pragma once
#include "multibody_types.hpp"

namespace mb {
// 对应 MATLAB: multibody_skew.m；定义 skew(a)*b = cross(a,b)。
Mat3 skew(const Vec3& a);

// 对应 MATLAB: multibody_euler_zyx.m
// T10 = Lx(phi)*Ly(theta)*Lz(psi)：NED 分量 -> 根机体轴分量（被动旋转）。
// Dinv 使 Euler_dot = Dinv*omega_body。
void euler_zyx(const Vec3& angles, Mat3& T10, Mat3& Dinv);

// 对应 MATLAB: multibody_velocity_mapping.m；J/G/A/解析偏导及 Adot。
void velocity_mapping(const Vec& q, const Vec& w, const Parameters& P, Maps& out);

// 对应 MATLAB: multibody_build_BH.m；qdot=B*w 及 Hamel 修正 H。
void build_BH(const Vec& q, const Vec& w, const Parameters& P, Mat& B, Mat& H);

// 对应 MATLAB: multibody_mass_terms.m。
// M=A' Mblk A; Mdot=Adot' Mblk A + A' Mblk Adot。
// Tq(6+a)=(A_eta(:,:,a)*w)' Mblk(A*w)。
void mass_terms(const Maps& maps, const Vec& w, const Parameters& P,
                Mat& M, Mat& Mdot, Vec& Tq);

// 对应 MATLAB: multibody_spring_gradient.m；弹簧属于内有势力。
void spring_gradient(const Vec& q, const Parameters& P, Vec& Vs_q, double& Vs);

// 对应 MATLAB: multibody_gravity_forces.m；重力属于质心外力。
void gravity_forces(const std::vector<Mat3>& T_abs, const Parameters& P, Vec& Fg);

// 对应 MATLAB: multibody_compute_terms.m，计算 qdot/wdot 及诊断中间量。
void compute_terms(const Vec& x, const Vec& Finput, const Parameters& P, Workspace& W);

// 对应 MATLAB: multibody_rhs.m；用户最终调用唯一动力学入口。
// x  = [q(6+m);w(6+m)]；Finput=每体6维质心载荷（不含重力和弹簧）。
void rhs(const Vec& x, const Vec& Finput, const Parameters& P,
         Workspace& W, Vec& dx);
} // namespace mb
