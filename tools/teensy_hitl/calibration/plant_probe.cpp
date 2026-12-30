// Offline three-aircraft parameter trials. The checked-in case is opened read-only.
#include "Iterator/GeneralizedAlphaIterator.h"
#include "Initialization/Trim_Flight_Mode_Lnm.h"
#include <cstdio>
using namespace tony;
namespace {
void adjust(TonyAircraft& a,const double* par) {
    require(a.count==3,"Expected case3");
    // Perturbations are relative to the currently installed case.
    a.redistributeMass(par[0],par[1]);
    for(int e=0;e<24;e++) {
        auto& f=a.beams[e].foil;
        if(e<12) {
            f.cla*=par[2];
            f.cle*=par[3]; f.cme*=par[3];
        } else if((e-12)%4<2) {
            f.cla*=par[4];
            f.cle*=par[5]; f.cme*=par[5];
        }
    }
}
// Keep the production trim solver and its 10 m/s default intact.
void trimAt(Trim& tr,double speed) {
    if(speed==10){ tr.solve(); return; }
    const auto& a=tr.a;
    const int n=6*(a.ng+a.ne)+5;
    V z=V::Zero(n);
    for(int i=0;i<a.ng;i++) z.segment<3>(6*i)=a.frame[i].transpose()*lbs*V3(speed,0,0);
    M jac(n,n);
    for(int k=0;k<a.limit;k++){
        V res=tr.balance(z);
        res[n-5]+=10-speed;
        if(res.lpNorm<Infinity>()<1.e-8) {
            tr.residual=res.lpNorm<Infinity>();
            tr.rate.tail(6*a.ng)=tr.eq.residual.tail(6*a.ng);
            return;
        }
        for(int j=0;j<n;j++){
            const double h=1.e-6*std::max(1.,std::abs(z[j]));
            V temp=z;temp[j]+=h;
            V hi=tr.balance(temp); temp[j]=z[j]-h;
            jac.col(j)=(hi-tr.balance(temp))/(2*h);
        }
        V increment=jac.partialPivLu().solve(res);
        z-=increment;
    }
    throw std::runtime_error("Trial trim failed");
}
void initialize(TonyAircraft& a,const double* par,double* info) {
    adjust(a,par);
    Trim tr(a);
    trimAt(tr,par[6]);
    a.x0=tr.state; a.dx0=tr.rate;
    a.trimAngle=tr.u.angle[1]; a.trimThrust=tr.u.thrust[0];
    info[0]=a.trimAngle;info[1]=a.trimThrust;info[2]=tr.residual;
    info[3]=a.x0[6*a.pose(a.mid)+1];
    // Assemble one-aircraft rigid-body inertias from the lumped nodal FEM.
    double mass=0; V3 com=V3::Zero();R inertia=R::Zero();
    for (int k=0;k<11;k++){
        const int i=k<5?4+k:19+k-5;
        const double w=(k==0 || k==4)?.5:1;
        auto& m=a.mass[i];const auto& x=a.xyz[i];
        mass+=w*m(0,0); com+=w*m(0,0)*x;
        inertia+=w*(a.frame[i]*m.bottomRightCorner<3,3>()*a.frame[i].transpose()-m(0,0)*cross(x)*cross(x));
    }
    com/=mass;
    inertia+=mass*cross(com)*cross(com);
    info[4]=mass;info[5]=-com[1];
    info[6]=inertia(1,1);info[7]=inertia(0,0);info[8]=inertia(2,2);
}
}
extern "C" __declspec(dllexport) int trimCase(const char* path,double* header,double* states){
    try {
        TonyAircraft a(path);
        require(a.count==3 && a.n==552,"Expected case3");
        Trim tr(a);
        tr.solve();
        header[0]=tr.u.thrust[0]; header[1]=tr.u.angle[1];
        Map<V>(states,a.n)=a.unpack(tr.state);
        Map<V>(states+a.n,a.n)=a.unpack(tr.rate);
        return 0;
    }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return -1;}
}

extern "C" __declspec(dllexport) int probe(const char* path,const double* par,double* info,
                                         double* linear,double* forcing,int n,const double* inputs,double* outputs){
    try{
        TonyAircraft a(path);initialize(a,par,info);
        Input u(a);
        if(linear){
            Equation eq(a);
            eq.calculate(a.x0,a.dx0,u);
            V base=eq.residual;
            info[9]=base.lpNorm<Infinity>();
            // Packed order: 31 velocities, 30 internal resultants, 31 poses.
            Map<M> A(linear,a.n,a.n), U(forcing,a.n,12);
            A.setZero();
            const int N=eq.system.size;
            for(int i=0;i<N;i++){
                B inv=-eq.system.derivative[i].inverse();
                for(int j=0;j<N;j++) if(eq.system.index[i*N+j]>=0)
                    A.block<6,6>(6*i,6*j)=inv*eq.system.at(i,j);
            }
            for (int j=0;j<12;j++){
                Input v=u;
                if(j<9) v.angle[3*a.engineOrder(j/3)+j%3]+=.001;
                else v.thrust[a.engineOrder(j-9)]+=.001;
                eq.calculate(a.x0,a.dx0,v);
                for(int i=0;i<N;i++) U.block<6,1>(6*i,j)=-eq.system.derivative[i].inverse()*
                    (eq.residual-base).segment<6>(6*i)/.001;
            }
        }
        if(n>0){
            Stepper sim(a);
            for(int k=0;k<n;k++){
                for(int j=0;j<3;j++){
                    int b=a.engineOrder(j);
                    u.angle.segment<3>(3*b)=Map<const V3>(inputs+12*k+3*j).array()+a.trimAngle;
                    u.thrust[b]=a.trimThrust+inputs[12*k+9+j];
                }
                require(sim.step(u,.002),"Integration failed");
                sim.eq.observe(sim.x,u,outputs+21*k,true);
            }
        }
        return 0;
    }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return -1;}
}

// Common longitudinal perturbations, each restarted around its own steady
// flight trim. Keep all 552 states and the production 2 ms integrator.
extern "C" __declspec(dllexport) int shortRuns(const char* path,const double* par,
        int count,int n,const double* initial,const double* input,double* output) {
    try {
        TonyAircraft a(path);
        double info[10]{};
        initialize(a,par,info);
        Input u(a);
        Stepper sim(a);
        for(int b=0;b<count;b++){
            sim.reset();
            const double q=initial[2*b], alpha=initial[2*b+1];
            for(int i=0;i<a.ng;i++) {
                sim.x.segment<3>(6*i)+=a.frame[i].transpose()*V3(0,-a.xyz[i].z()*q,a.xyz[i].y()*q-par[6]*alpha);
                sim.x.segment<3>(6*i+3)+=a.frame[i].transpose()*V3(q,0,0);
            }
            for(int k=0;k<n;k++){
                const int idx=b*n+k;
                for(int j=0;j<3;j++) {
                    u.angle[3*j]=u.angle[3*j+2]=a.trimAngle+input[2*idx+1];
                    u.angle[3*j+1]=a.trimAngle+input[2*idx];
                }
                require(sim.step(u,.002),"Integration failed");
                double pitch=0;
                for(int j=0;j<3;j++) pitch+=sim.x[6*a.engine(j)+3]/3.;
                output[idx]=pitch-q;
            }
        }
        return 0;
    } catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return -1;}
}
