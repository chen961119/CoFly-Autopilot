#pragma once
#include "../cases/TonyAircraft.h"
namespace tony {
// With identity modes each nonzero gamma slice is confined to one node or edge.
struct Projection {
    struct Edge { B lambda[2],avg[2]; };
    std::vector<Edge> op;
    explicit Projection(const TonyAircraft& a):op(a.ne){
        B E=B::Zero();E.bottomLeftCorner<3,3>()=cross(V3::UnitX());
        for(int i=0;i<a.ne;i++)for(int k=0;k<2;k++){
            const auto& b=a.beams[i];
            op[i].avg[k]=.5*b.T[k].transpose();
            op[i].lambda[k]=(k?-1.:1.)*b.T[k]+b.length*.5*b.T[k]*E;
        }
    }
};
}
