#include "multibody_types.hpp"
#include <Eigen/Cholesky>
#include <limits>

namespace mb {
void Parameters::validate() const {
    require(N >= 1, "P.N must be >= 1");
    require(m >= 0 && n == 6+m, "P.n must equal 6+P.m");
    const auto sz = static_cast<size_t>(N);
    require(parent.size()==sz && side.size()==sz && mode.size()==sz &&
            dof.size()==sz && joint_start.size()==sz && mass.size()==sz &&
            inertia.size()==sz, "Body array lengths must equal N");
    require(active_axis.size()==static_cast<size_t>(m), "active_axis length must be m");
    require(parent[0]==-1 && mode[0]==0 && side[0]==0 && dof[0]==0,
            "Root fields must be -1/0/0/0 in C++");
    require(r_parent.rows()==3 && r_parent.cols()==N &&
            r_child.rows()==3 && r_child.cols()==N, "lever arms must be 3xN");
    require(Mblk.rows()==6*N && Mblk.cols()==6*N, "Mblk must be 6N x 6N");
    require(k_full.size()==2*(N-1) && eta0_full.size()==2*(N-1),
            "k_full / eta0_full must be 2(N-1)");
    require(r_parent.allFinite() && r_child.allFinite() && Mblk.allFinite() &&
            k_full.allFinite() && eta0_full.allFinite() && gNED.allFinite(),
            "Nonfinite parameter data");
    int count = 0;
    for(int i=0;i<N;++i) {
        require(mass[i]>0 && std::isfinite(mass[i]), "Mass must be finite positive");
        require(inertia[i].allFinite(), "Inertia must be finite");
        if(i==0) continue;
        require(parent[i]>=0 && parent[i]<i, "Topological order must have parent[i]<i");
        require(side[i]==1 || side[i]==2, "side must be 1 or 2");
        require(mode[i]>=1 && mode[i]<=3, "mode must be 1/2/3");
        require(dof[i]==(mode[i]==3 ? 2 : 1), "dof mismatches mode");
        require(joint_start[i]==count, "joint_start must follow active mechanical order");
        count += dof[i];
    }
    require(count==m, "Sum of dof does not equal m");
    for(int a=0;a<m;++a) {
        const int full=active_axis[a];
        require(full>=0 && full<2*(N-1), "active_axis out of bounds");
        int owner=full/2+1;
        int type=full%2;
        require((mode[owner]==3) || (mode[owner]==1 && type==0) ||
                (mode[owner]==2 && type==1), "active_axis mismatches mode");
        require((a==0 || active_axis[a-1]<full), "active_axis must be strictly increasing");
    }
    for(Eigen::Index k=0;k<k_full.size();++k)
        require(k_full(k)>=0, "Spring stiffness must be >= 0");
    // 校验复制后的 Mblk 是否与实际 P.mass/P.inertia 一致，防止参数陈旧。
    // 按 MATLAB V1.2 的初始化公式检查，不重新构建正式使用的 Mblk。
    for(int i=0;i<N;++i) {
        Mat3 Ii=inertia[i];
        require((Ii-Ii.transpose()).norm()<1e-10*std::max(1.0,Ii.norm()),
                "Inertia must be symmetric");
        Eigen::LLT<Mat3> chol(Ii);
        require(chol.info()==Eigen::Success, "Inertia must be SPD");
        require((Mblk.block<3,3>(6*i,6*i)-mass[i]*Mat3::Identity()).norm()
                 <1e-10*std::max(1.0,mass[i]), "Mblk mass block inconsistent");
        require((Mblk.block<3,3>(6*i+3,6*i+3)-Ii).norm()
                 <1e-10*std::max(1.0,Ii.norm()), "Mblk inertia block inconsistent");
    }
}

Workspace::Workspace(const Parameters& P) {
    terms.B = Mat::Zero(P.n,P.n);
    terms.H = Mat::Zero(P.n,P.n);
    terms.M = Mat::Zero(P.n,P.n);
    terms.Mdot = Mat::Zero(P.n,P.n);
    terms.Tq = Vec::Zero(P.n);
    terms.Vs_q = Vec::Zero(P.n);
    terms.Fg = Vec::Zero(6*P.N);
    terms.Fb = Vec::Zero(6*P.N);
    terms.Q = Vec::Zero(P.n);
    terms.rhs = Vec::Zero(P.n);
    terms.qdot = Vec::Zero(P.n);
    terms.wdot = Vec::Zero(P.n);
    terms.maps.T_abs.resize(P.N,Mat3::Identity());
    terms.maps.T_local.resize(P.N,Mat3::Identity());
    terms.maps.T_phi.resize(P.N,Mat3::Zero());
    terms.maps.T_theta.resize(P.N,Mat3::Zero());
    terms.maps.SparentT.resize(P.N,Mat3::Zero());
    terms.maps.SchildT.resize(P.N,Mat3::Zero());
    terms.maps.G_phi.resize(P.N,Mat32::Zero());
    terms.maps.G_theta.resize(P.N,Mat32::Zero());
    terms.maps.P6all.resize(P.N,Mat6::Zero());
    const int aux=3*P.N+3;
    terms.maps.J = Mat::Zero(6*P.N,aux);
    terms.maps.G = Mat::Zero(aux,P.n);
    terms.maps.A = Mat::Zero(6*P.N,P.n);
    terms.maps.Adot = Mat::Zero(6*P.N,P.n);
    terms.maps.J_eta.assign(P.m,Mat::Zero(6*P.N,aux));
    terms.maps.G_eta.assign(P.m,Mat::Zero(aux,P.n));
    terms.maps.A_eta.assign(P.m,Mat::Zero(6*P.N,P.n));
}
} // namespace mb
