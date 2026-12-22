#include "multibody_core.hpp"
namespace mb {
void mass_terms(const Maps& maps,const Vec& w,const Parameters& P,
                Mat& M,Mat& Mdot,Vec& Tq) {
    // 保留 V1.2 Mblk 的完整矩阵形式；仅在 P 初始化时构建/复制一次。
    const Mat& A=maps.A;
    const Mat& Adot=maps.Adot;
    const Mat& Mblk=P.Mblk;
    M.noalias()=A.transpose()*Mblk*A;
    Mdot.noalias()=Adot.transpose()*Mblk*A;
    Mdot.noalias()+=A.transpose()*Mblk*Adot;
    Tq.setZero(P.n);
    const Vec v=A*w;
    const Vec Mv=Mblk*v;
    for(int a=0;a<P.m;++a) {
        Tq(6+a)=(maps.A_eta[a]*w).dot(Mv);
    }
}
} // namespace mb
