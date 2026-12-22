#pragma once
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace tony {
using namespace Eigen;
using V=VectorXd;
using M=MatrixXd;
using V3=Vector3d;
using R=Matrix3d;
using V6=Matrix<double,6,1>;
using B=Matrix<double,6,6>;
using Clock=std::chrono::steady_clock;
inline double ms(Clock::time_point a){return std::chrono::duration<double,std::milli>(Clock::now()-a).count();}
inline void require(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
inline R cross(const V3& x){
    R z; z<<0,-x.z(),x.y(), x.z(),0,-x.x(), -x.y(),x.x(),0; return z;
}
inline const R lbs=(R()<<0,1,0, 1,0,0, 0,0,-1).finished();
inline R rotation(const V3& a){
    return (AngleAxisd(a[2],V3::UnitZ())*AngleAxisd(a[1],V3::UnitY())*
            AngleAxisd(a[0],V3::UnitX())).toRotationMatrix();
}
inline V3 angles(const R& t) {
    return {atan2(t(2,1),t(2,2)),asin(-t(2,0)),atan2(t(1,0),t(0,0))};
}
inline B twice(const R& t) {
    B m=B::Zero();m.topLeftCorner<3,3>()=m.bottomRightCorner<3,3>()=t;return m;
}
inline B L1(const V6& v){
    B m=twice(cross(v.tail<3>()));m.bottomLeftCorner<3,3>()=cross(v.head<3>());return m;
}
inline B L2(const V6& q){
    B m=B::Zero();m.topRightCorner<3,3>()=m.bottomLeftCorner<3,3>()=cross(q.head<3>());
    m.bottomRightCorner<3,3>()=cross(q.tail<3>());return m;
}
}
