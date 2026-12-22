#include "All_Euler_Lnm.h"
#include "../Terms/AeroPatilNode.h"
namespace tony {
void Equation::calculate(const V& x,const V& dx,const Input& u){
    system.clear(); loads.setZero(); residual.setZero();
    loads.col(3)=u.follower;
    for(int j=0;j<a.count;j++)loads(6*a.engine(j)+1,1)=u.thrust[j];
    for(int i=0;i<a.ng;i++)node(i,x,dx,u);
    for(int e=0;e<a.ne;e++)edge(e,x,dx,u);
    residual.head(6*a.ng)+=loads.rowwise().sum();
}

void Equation::node(int i,const V& x,const V& dx,const Input& u){
    int p=a.pose(i);
    const V6 v=x.segment<6>(6*i),fixed=u.fixed.segment<6>(6*i);
    const V3 ang=x.segment<3>(6*p);
    const R rot=rotation(ang),T=rot*lbs;
    const B& mass=a.mass[i];
    const V6 momentum=mass*v;
    const B ad=L1(v);
    loads.col(2).segment<6>(6*i)=twice(T.transpose())*fixed;
    residual.segment<6>(6*i)=-ad*momentum-mass*dx.segment<6>(6*i);
    B& j=system.at(i,i);
    j.noalias()=-ad*mass;
    for(int k=0;k<6;k++)j.col(k).noalias()-=L1(V6::Unit(k))*momentum;

    double s=sin(ang[0]),c=cos(ang[0]),t=tan(ang[1]),d=1/cos(ang[1]);
    require(std::abs(d)<1e12,"Euler singularity");
    R H;H<<1,s*t,c*t, 0,c,-s, 0,s*d,c*d;
    V3 w=lbs*v.tail<3>();
    residual.segment<3>(6*p)=H*w-dx.segment<3>(6*p);
    residual.segment<3>(6*p+3)=T*v.head<3>()-dx.segment<3>(6*p+3);
    B& k=system.at(p,i);
    k.topRightCorner<3,3>()=H*lbs;
    k.bottomLeftCorner<3,3>()=T;
    B& m=system.at(p,p);
    double y=c*w[1]-s*w[2],z=s*w[1]+c*w[2];
    m.topLeftCorner<3,3>()<<t*y,d*d*z,0,-z,0,0,d*y,d*t*z,0;
    R omega;omega<<1,0,-sin(ang[1]),0,c,s/d,0,-s,c/d;
    for(int l=0;l<3;l++){
        R dt=rot*cross(omega.col(l))*lbs;
        system.at(i,p).col(l)=twice(dt.transpose())*fixed;
        m.block<3,1>(3,l)=dt*v.head<3>();
    }
}

void Equation::edge(int e,const V& x,const V& dx,const Input& u){
    const auto& b=a.beams[e];
    const auto& op=projection.op[e];
    int t=a.ng+e;
    const double L=b.length;
    const V6 q=x.segment<6>(6*t),strain=b.C*q;
    V6 mid=V6::Zero(),gust=V6::Zero(),div=V6::Zero();
    for(int k=0;k<2;k++){
        int i=b.node[k];
        mid.noalias()+=op.avg[k]*x.segment<6>(6*i);
        gust.noalias()+=op.avg[k]*u.gust.segment<6>(6*i);
        div.noalias()+=op.lambda[k].transpose()*x.segment<6>(6*i);
    }
    const B l2=L*L2(q),l1=L*L1(mid).transpose();
    const V6 g2=l2*strain;
    residual.segment<6>(6*t)=l1*strain-div-L*b.C*dx.segment<6>(6*t);
    B dg2=l2*b.C,dg3;
    for(int k=0;k<6;k++){
        dg2.col(k).noalias()+=L*L2(V6::Unit(k))*strain;
        dg3.col(k).noalias()=L*L1(V6::Unit(k)).transpose()*strain;
    }
    system.at(t,t).noalias()=l1*b.C;
    for(int k=0;k<2;k++){
        int i=b.node[k];
        residual.segment<6>(6*i)+=op.lambda[k]*q-op.avg[k].transpose()*g2;
        system.at(i,t)=op.lambda[k]-op.avg[k].transpose()*dg2;
        system.at(t,i)=-op.lambda[k].transpose()+dg3*op.avg[k];
    }
    const Foil& f=b.foil;
    if(f.b<=0)return;
    Strip base(mid-gust,f,a.density,0,false);
    for(int k=0;k<2;k++){
        int i=b.node[k];
        B dist=L*op.avg[k].transpose();
        loads.col(0).segment<6>(6*i).noalias()+=dist*base.force;
        B j=dist*base.jac;
        for(int l=0;l<2;l++)system.at(i,b.node[l]).noalias()+=j*op.avg[l];
    }
    if(f.group>=0){
        int i=f.node;
        Strip surface(x.segment<6>(6*i)-u.gust.segment<6>(6*i),f,a.density,u.angle[f.group],true);
        loads.col(0).segment<6>(6*i).noalias()+=L*b.deflect*surface.force;
        system.at(i,i).noalias()+=L*b.deflect*surface.jac;
    }
}

void Equation::observe(const V& x,const Input& u,double* out,bool wire)const {
    for(int j=0;j<(wire?a.count:a.ng);j++){
        int i=wire?a.engine(a.engineOrder(j)):j;
        Map<V6> y(out+7*j);
        y.head<3>()=x.segment<3>(6*a.pose(i));
        y.tail<3>()=lbs*x.segment<3>(6*i+3);
        if(wire)y*=180/3.14159265358979323846;
        out[7*j+6]=(x.segment<3>(6*i)-u.gust.segment<3>(6*i)).norm();
    }
}
}
