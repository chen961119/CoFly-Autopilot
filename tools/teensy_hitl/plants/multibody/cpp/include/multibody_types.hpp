#pragma once
// ============================================================================
// N 机多刚体动力学 C++ V1.0 —— 通用数据结构
// 来源：MATLAB V1.2 (2026-11-08)；与 MATLAB 状态/符号定义保持一致。
// 仅用于数值计算；不依赖 MATLAB mex.h 或 Simulink simstruc.h。
// ============================================================================
#include <Eigen/Dense>
#include <vector>
#include <stdexcept>
#include <cmath>
#include <string>

namespace mb {
using Mat = Eigen::MatrixXd;
using Vec = Eigen::VectorXd;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double,6,6>;
using Mat32 = Eigen::Matrix<double,3,2>;
using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double,6,1>;

struct Parameters {
    int N = 0, m = 0, n = 0;
    // 初始化包装层统一将 MATLAB 的 parent(根)=0 转为 C++ -1，其余 -1。
    // side/mode 是物理枚举，不作减 1：左=1，右=2，单滚转=1，单俯仰=2，双轴=3。
    std::vector<int> parent, side, mode, dof, joint_start, active_axis;
    std::vector<double> mass;
    std::vector<Mat3> inertia;
    Mat r_parent, r_child;      // 3 x N，父质心->铰链、铰链->子质心
    Mat Mblk;                   // 6N x 6N，MATLAB 初始化后复制一次
    Vec k_full, eta0_full;      // 2(N-1) x 1，完整候选机械轴序列
    Vec3 gNED = Vec3::Zero();  // 惯性 NED 重力向量

    void validate() const;
};

struct Maps {
    std::vector<Mat3> T_local, T_abs;    // 对应 MATLAB Maps.T_local/T_abs(:,:,i)
    std::vector<Mat3> T_phi,T_theta,SparentT,SchildT; // 解析偏导递推缓存
    std::vector<Mat32> G_phi,G_theta;
    std::vector<Mat6> P6all;
    Mat J, G, A, Adot;
    std::vector<Mat> J_eta, G_eta, A_eta; // 每个 a 存放 MATLAB (:,:,a)
};

struct Terms {
    Maps maps;
    Mat B, H, M, Mdot;
    Vec Tq, Vs_q, Fg, Fb, Q, rhs, qdot, wdot;
    double Vs = 0.0;
};

// Workspace 由每个 MEX 句柄/S-Function 实例独立持有。
// 第一版保持易审查性，内部运算有局部临时矩阵；后续再作热点优化。
struct Workspace {
    Terms terms;
    explicit Workspace(const Parameters& P);
};

inline void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument(message);
}
} // namespace mb
