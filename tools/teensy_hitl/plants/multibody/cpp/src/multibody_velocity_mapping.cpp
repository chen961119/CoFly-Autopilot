#include "multibody_core.hpp"

namespace mb {
void velocity_mapping(const Vec& q, const Vec& w, const Parameters& P, Maps& map) {
    // 对应 MATLAB multibody_velocity_mapping.m。为便于核对，保持相同的循环顺序：
    // (1) 递推 T/J、填 G；(2) 对每个机械角递推 J_eta、填 G_eta；
    // (3) A=JG，A_eta=J_eta*G+J*G_eta，Adot=Σ A_eta*w(6+a)。
    // C++ 索引 i/j/a 均为 0-based；根机 i=0，活动角 q(6+a)。
    const int N=P.N, m=P.m, n=P.n, aux=3*N+3;
    require(q.size()==n && w.size()==n, "velocity_mapping: invalid q or w length");
    map.J.setZero(); map.G.setZero(); map.A.setZero(); map.Adot.setZero();
    map.J.block(0,0,6,6).setIdentity();
    map.G.block(0,0,6,6).setIdentity();
    map.T_local[0].setIdentity();
    Mat3 unusedD;
    euler_zyx(q.segment<3>(3),map.T_abs[0],unusedD);
    const Vec3 ex(1,0,0), ey(0,1,0);
    const Mat3 Sx=skew(ex), Sy=skew(ey);

    for(int i=1;i<N;++i) {
        const int j=P.parent[i];
        const int d=P.dof[i];
        const int start=P.joint_start[i];
        double phi=0.0,theta=0.0;
        if(P.mode[i]==1) phi=q(6+start);
        else if(P.mode[i]==2) theta=q(6+start);
        else { phi=q(6+start); theta=q(6+start+1); }
        const double cp=std::cos(phi),sp=std::sin(phi);
        const double ct=std::cos(theta),st=std::sin(theta);
        Mat3 Lx,Ly;
        Lx << 1,0,0, 0,cp,sp, 0,-sp,cp;
        Ly << ct,0,-st, 0,1,0, st,0,ct;
        const Mat3 Lx_phi=(-Sx*Lx).eval();
        const Mat3 Ly_theta=(-Sy*Ly).eval();
        Mat3 T;
        Mat32 Gbar=Mat32::Zero(),Gbar_phi=Mat32::Zero(),Gbar_theta=Mat32::Zero();
        if(P.side[i]==1) {
            // 左支：T=Ly*Lx；滚转轴按 theta 投影。
            T=Ly*Lx;
            map.T_phi[i]=Ly*Lx_phi;
            map.T_theta[i]=Ly_theta*Lx;
            Gbar << ct,0, 0,1, st,0;
            Gbar_theta << -st,0, 0,0, ct,0;
        } else {
            // 右支：T=Lx*Ly；俯仰轴按 phi 投影。
            T=Lx*Ly;
            map.T_phi[i]=Lx_phi*Ly;
            map.T_theta[i]=Lx*Ly_theta;
            Gbar << 1,0, 0,cp, 0,-sp;
            Gbar_phi << 0,0, 0,-sp, 0,-cp;
        }
        map.T_local[i]=T;
        map.T_abs[i]=T*map.T_abs[j];
        map.G_phi[i]=Gbar_phi;
        map.G_theta[i]=Gbar_theta;

        const int ownG=6+3*(i-1); // MATLAB 6+3*(iMAT-2)+1 -> C++ 从 0 开始
        const int ownW=6+start;
        if(P.mode[i]==1) map.G.block(ownG,ownW,3,1)=Gbar.col(0);
        else if(P.mode[i]==2) map.G.block(ownG,ownW,3,1)=Gbar.col(1);
        else map.G.block(ownG,ownW,3,d)=Gbar;

        // skew(r).'=-skew(r)，保持 MATLAB 原来的有向力臂定义。
        const Mat3 SparentT=skew(P.r_parent.col(i)).transpose();
        const Mat3 SchildT=skew(P.r_child.col(i)).transpose();
        map.SparentT[i]=SparentT;
        map.SchildT[i]=SchildT;
        const Mat3 R=(T*SparentT+SchildT*T).eval(); // 原报告 Rij
        Mat6 P6=Mat6::Zero();
        P6.block<3,3>(0,0)=T;
        P6.block<3,3>(0,3)=R;
        P6.block<3,3>(3,3)=T;
        map.P6all[i]=P6;
        // MATLAB: J(rows,:) = P6 * J(parentRows,:)
        // 这里左乘整个父机的 6×aux 子矩阵，即一次递推所有辅助速度列 k。
        map.J.block(6*i,0,6,aux).noalias()=P6*map.J.block(6*j,0,6,aux);
        // MATLAB: J(rows,ownGstart:ownGstart+2) += [SchildT;eye(3)]
        map.J.block<3,3>(6*i,ownG)+=SchildT;
        map.J.block<3,3>(6*i+3,ownG)+=Mat3::Identity();
    }
    for(int a=0;a<m;++a) {
        Mat& Ja=map.J_eta[a];
        Mat& Ga=map.G_eta[a];
        Ja.setZero(); Ga.setZero();
        // 1106 full 机械轴按 [phi2,theta2,phi3,theta3,...] 排列。
        const int full=P.active_axis[a];
        const int owner=full/2+1;
        const int axisType=full%2; // 0 滚转，1 俯仰
        for(int i=1;i<N;++i) {
            const int j=P.parent[i];
            Mat6 dP6=Mat6::Zero();
            if(i==owner) {
                const Mat3& dT = (axisType==0 ? map.T_phi[i] : map.T_theta[i]);
                const Mat32& dGbar=(axisType==0 ? map.G_phi[i] : map.G_theta[i]);
                const Mat3 dR=(dT*map.SparentT[i]+map.SchildT[i]*dT).eval();
                dP6.block<3,3>(0,0)=dT;
                dP6.block<3,3>(0,3)=dR;
                dP6.block<3,3>(3,3)=dT;
                const int ownG=6+3*(i-1);
                const int ownW=6+P.joint_start[i];
                if(P.mode[i]==1) Ga.block(ownG,ownW,3,1)=dGbar.col(0);
                else if(P.mode[i]==2) Ga.block(ownG,ownW,3,1)=dGbar.col(1);
                else Ga.block(ownG,ownW,3,2)=dGbar;
            }
            // MATLAB: J_eta(row,:,a)=dP6*J(parentRow,:) + P6all(:,:,i)*J_eta(parentRow,:,a)
            // 相对局部 B_i=[SchildT;I] 与机械角无关，因此没有 dB_i 项。
            Ja.block(6*i,0,6,aux) =
                dP6*map.J.block(6*j,0,6,aux)+
                map.P6all[i]*Ja.block(6*j,0,6,aux);
        }
    }
    map.A.noalias()=map.J*map.G;
    for(int a=0;a<m;++a) {
        map.A_eta[a].noalias()=map.J_eta[a]*map.G;
        map.A_eta[a].noalias()+=map.J*map.G_eta[a];
        map.Adot.noalias()+=map.A_eta[a]*w(6+a); // qdot(6+a)=w(6+a)
    }
}
} // namespace mb
