#pragma once
#include "../cases/TonyAircraft.h"
namespace tony {
struct Strip {
    V6 force=V6::Zero();
    B jac=B::Zero();
    Strip(const V6& v,const Foil& f,double density,double deflection,bool surface);
};
}
