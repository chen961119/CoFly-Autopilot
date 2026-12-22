#include "multibody_core.hpp"
namespace mb {
void gravity_forces(const std::vector<Mat3>& T_abs,const Parameters& P,Vec& Fg) {
    // NED -> 每机体轴的重力分量，力作用于质心，重力矩直接为零。
    Fg.setZero(6*P.N);
    for(int i=0;i<P.N;++i)
        Fg.segment<3>(6*i).noalias()=P.mass[i]*(T_abs[i]*P.gNED);
}
} // namespace mb
