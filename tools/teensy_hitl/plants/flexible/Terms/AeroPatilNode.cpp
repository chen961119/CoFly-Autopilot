#include "AeroPatilNode.h"
namespace tony {
Strip::Strip(const V6& v,const Foil& f,double density,double de,bool surface){
    const double b=f.b,h=f.a*b,y=v[1],w=v[3],z=v[2]+h*w;
    const double c=surface?f.cle*de:f.cl,d=surface?0:f.cd,k=surface?0:f.cla,m=surface?f.cme*de:f.cm;
    double u=std::sqrt(y*y+z*z),s=density*b;
    require(u>0,"Zero section speed");
    force[1]=s*(-c*z*u+k*z*z-d*y*u);
    force[2]=s*(c*y*u-k*y*z-d*z*u+k*y*w*b*.5);
    force[3]=s*b*(2*u*u*m-k*y*w*b*.25)+(f.a+.5)*b*force[2];
    // The library differentiates at V(3)+a*b*V(4) AFTER shifting V(3).
    // Preserve that evaluation point even though the force uses only one shift.
    const double t=z+h*w;
    u=std::sqrt(y*y+t*t);
    require(u>0,"Singular section Jacobian");
    jac(1,1)=s*(-c*t*y/u-d*(u+y*y/u));
    jac(1,2)=s*(-c*(u+t*t/u)+2*k*t-d*y*t/u);
    jac(2,1)=s*(c*(u+y*y/u)-k*t-d*t*y/u+k*w*b*.5);
    jac(2,2)=s*(c*y*t/u-k*y-d*(u+t*t/u));
    jac(3,1)=s*b*(4*y*m-k*w*b*.25);
    jac(3,2)=s*b*4*t*m;
    jac.col(3)=h*jac.col(2);
    jac(2,3)+=s*k*y*b*.5;
    jac(3,3)-=s*b*b*k*y*.25;
    jac.row(3)+=(f.a+.5)*b*jac.row(2);
}
}
