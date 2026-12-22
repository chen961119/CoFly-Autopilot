#include "Trim_Flight_Mode_Lnm.h"
namespace tony {
void Trim::recover(const V& z){
    int base=6*(a.ng+a.ne);
    state.head(base)=z.head(base);
    state.segment<3>(6*a.pose(a.mid))<<z[base],z[base+1],0;
    state.segment<3>(6*a.pose(a.mid)+3)=lbs*a.xyz[a.mid];
    for(int i:a.order)if(i!=a.mid){
        int j=a.parent[i],e=a.edge[i];
        auto& b=a.beams[e];
        int k=b.node[0]==j?0:1;
        double h=k?-b.length:b.length;
        V6 g=b.C*z.segment<6>(6*(a.ng+e));
        V3 theta=h*g.tail<3>();
        double f=theta.squaredNorm(),r=sqrt(f);
        double v=r<1e-4?1-f/6+f*f/120:sin(r)/r;
        double w=r<1e-4?.5-f/24+f*f/720:(1-cos(r))/f;
        double y=r<1e-4?1./6-f/120+f*f/5040:(1-v)/f;
        R K=cross(theta),K2=K*K;
        R start=rotation(state.segment<3>(6*a.pose(j)))*lbs*b.T[k].topLeftCorner<3,3>();
        R end=start*(R::Identity()+v*K+w*K2);
        V3 dr=h*(R::Identity()+w*K+y*K2)*(V3::UnitX()+g.head<3>());
        state.segment<3>(6*a.pose(i))=angles(end*b.T[1-k].topLeftCorner<3,3>().transpose()*lbs);
        state.segment<3>(6*a.pose(i)+3)=state.segment<3>(6*a.pose(j)+3)+start*dr;
    }
    u.angle.setConstant(z[base+2]);
    u.angle.head(u.angle.size()/2).array()-=z[base+3];
    u.angle.tail(u.angle.size()/2).array()+=z[base+3];
    u.thrust.setConstant(z[base+4]);
}
V Trim::balance(const V& z){
    recover(z);
    eq.calculate(state,rate,u);
    V result(z.size());
    result.head(z.size()-5)=eq.residual.head(z.size()-5);
    result.tail<5>()<<state.segment<3>(6*a.mid).norm()-10,
        eq.residual[6*a.pose(a.mid)+5],state.segment<3>(6*a.mid+3);
    return result;
}
int Trim::solve(){
    int n=6*(a.ng+a.ne)+5;
    V z=V::Zero(n);
    for(int i=0;i<a.ng;i++)z.segment<3>(6*i)=a.frame[i].transpose()*lbs*V3(10,0,0);
    rate.setZero();
    M jac(n,n);
    for(int k=1;k<=a.limit;k++){
        V rhs=-balance(z);
        for(int j=0;j<n;j++){
            double eps=1e-6*std::max(1.,std::abs(z[j]));
            V temp=z;temp[j]+=eps;
            V hi=balance(temp);temp[j]=z[j]-eps;
            jac.col(j)=(hi-balance(temp))/(2*eps);
        }
        PartialPivLU<M> lu(jac);
        V d=lu.solve(rhs);
        require(d.allFinite()&&(jac*d-rhs).norm()<1e-8,"Trim linear solve");
        if(d.norm()<a.tolerance){
            residual=balance(z).lpNorm<Infinity>();
            rate.tail(6*a.ng)=eq.residual.tail(6*a.ng);
            require(residual<1e-5&&std::abs(z[n-2])<1e-6,"Trim residual");
            return k;
        }
        z+=d;
    }
    throw std::runtime_error("Trim failed to converge");
}
}
