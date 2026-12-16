#pragma once
#include "matlab_parameters.hpp"
#include "multibody_core.hpp"
#include <chrono>
using namespace mb;
struct Model {
    Parameters P;
    Workspace W;
    Vec external,F;
    double rho;
    double S; double b; double c; double MinSpeed; double MaxAbsAlpha; double CL0; double CLalpha; double CLq; double CLde; double CLdaL; double CLdaR; double CD0; double CDalpha; double CDalpha2; double CDdaL; double CDdaR; double CDdaL2; double CDdaR2; double CDde; double CDde2; double CYbeta; double CYp; double CYr; double CYdaL; double CYdaR; double Clbeta; double Clp; double Clr; double CldaL; double CldaR; double Cm0; double Cmalpha; double Cmq; double Cmde; double CmdaL; double CmdaR; double Cnbeta; double Cnp; double Cnr; double CndaL; double CndaR;
    Vec3 kappaL,deltaCD,kappaAL,kappaAR,CY0,Cl0,Cn0,T0,Tau0,U0,KTau,KU;
    Mat32 CYeta;
    explicit Model(const mxArray* input):P(mbmat::readParameters(mbmat::field(input,"P3"))),
         W(P),external(mbmat::doubles(input,"External3",6*P.N)),F(6*P.N){
        require(P.N<=7 && P.m==P.N-1,"Expected roll hinges and at most seven bodies");
        for(int k=1;k<P.N;k++)require(P.mode[k]==1,"Only roll hinges are supported");
        const mxArray* a=mbmat::field(input,"Aero3");
        const mxArray* t=mbmat::field(input,"Linear3");
        rho=mbmat::doubles(input,"Rho3",1)[0];
        S=mbmat::doubles(a,"S",1)[0];
        b=mbmat::doubles(a,"b",1)[0];
        c=mbmat::doubles(a,"c",1)[0];
        MinSpeed=mbmat::doubles(a,"MinSpeed",1)[0];
        MaxAbsAlpha=mbmat::doubles(a,"MaxAbsAlpha",1)[0];
        CL0=mbmat::doubles(a,"CL0",1)[0];
        CLalpha=mbmat::doubles(a,"CLalpha",1)[0];
        CLq=mbmat::doubles(a,"CLq",1)[0];
        CLde=mbmat::doubles(a,"CLde",1)[0];
        CLdaL=mbmat::doubles(a,"CLdaL",1)[0];
        CLdaR=mbmat::doubles(a,"CLdaR",1)[0];
        CD0=mbmat::doubles(a,"CD0",1)[0];
        CDalpha=mbmat::doubles(a,"CDalpha",1)[0];
        CDalpha2=mbmat::doubles(a,"CDalpha2",1)[0];
        CDdaL=mbmat::doubles(a,"CDdaL",1)[0];
        CDdaR=mbmat::doubles(a,"CDdaR",1)[0];
        CDdaL2=mbmat::doubles(a,"CDdaL2",1)[0];
        CDdaR2=mbmat::doubles(a,"CDdaR2",1)[0];
        CDde=mbmat::doubles(a,"CDde",1)[0];
        CDde2=mbmat::doubles(a,"CDde2",1)[0];
        CYbeta=mbmat::doubles(a,"CYbeta",1)[0];
        CYp=mbmat::doubles(a,"CYp",1)[0];
        CYr=mbmat::doubles(a,"CYr",1)[0];
        CYdaL=mbmat::doubles(a,"CYdaL",1)[0];
        CYdaR=mbmat::doubles(a,"CYdaR",1)[0];
        Clbeta=mbmat::doubles(a,"Clbeta",1)[0];
        Clp=mbmat::doubles(a,"Clp",1)[0];
        Clr=mbmat::doubles(a,"Clr",1)[0];
        CldaL=mbmat::doubles(a,"CldaL",1)[0];
        CldaR=mbmat::doubles(a,"CldaR",1)[0];
        Cm0=mbmat::doubles(a,"Cm0",1)[0];
        Cmalpha=mbmat::doubles(a,"Cmalpha",1)[0];
        Cmq=mbmat::doubles(a,"Cmq",1)[0];
        Cmde=mbmat::doubles(a,"Cmde",1)[0];
        CmdaL=mbmat::doubles(a,"CmdaL",1)[0];
        CmdaR=mbmat::doubles(a,"CmdaR",1)[0];
        Cnbeta=mbmat::doubles(a,"Cnbeta",1)[0];
        Cnp=mbmat::doubles(a,"Cnp",1)[0];
        Cnr=mbmat::doubles(a,"Cnr",1)[0];
        CndaL=mbmat::doubles(a,"CndaL",1)[0];
        CndaR=mbmat::doubles(a,"CndaR",1)[0];
        kappaL=mbmat::doubles(a,"kappaL",3);
        deltaCD=mbmat::doubles(a,"deltaCD",3);
        kappaAL=mbmat::doubles(a,"kappaAL",3);
        kappaAR=mbmat::doubles(a,"kappaAR",3);
        CY0=mbmat::doubles(a,"CY0",3);
        Cl0=mbmat::doubles(a,"Cl0",3);
        Cn0=mbmat::doubles(a,"Cn0",3);
        CYeta=mbmat::matrix(a,"CYeta",3,2);
        T0=mbmat::doubles(t,"T0",3);
        Tau0=mbmat::doubles(t,"Tau0",3);
        U0=mbmat::doubles(t,"U0",3);
        KTau=mbmat::doubles(t,"KTau",3);
        KU=mbmat::doubles(t,"KU",3);
    }
    // Recursive body-frame velocities, parent before child. Each joint is a roll.
    Vec3 velocity[7],rate[7];
    double phi[7];
    void kinematics(const Vec& x){
        velocity[0]=x.segment<3>(P.n);
        rate[0]=x.segment<3>(P.n+3);
        phi[0]=x[3];
        for(int k=1;k<P.N;k++){
            const int parent=P.parent[k];
            Mat3 R=Eigen::AngleAxisd(-x[5+k],Vec3::UnitX()).toRotationMatrix();
            velocity[k]=R*(velocity[parent]+rate[parent].cross(Vec3(P.r_parent.col(k))));
            rate[k]=R*rate[parent]+Vec3(x[P.n+5+k],0,0);
            velocity[k]+=rate[k].cross(Vec3(P.r_child.col(k)));
            phi[k]=phi[parent]+x[5+k];
        }
    }
    void observe(const Vec& x,double* wire){
        kinematics(x);
        for(int k=0;k<P.N;k++){
            Eigen::Map<Vec6> obs(wire+7*k);
            obs<<phi[k],x[4],x[5],rate[k];
            obs*=180/std::acos(-1.);
            wire[7*k+6]=velocity[k].norm();
        }
    }
    void derivative(const Vec& x,const uint16_T* pwm,Vec& dx){
        F=external;
        kinematics(x);
        for(int k=0;k<P.N;k++){
            const auto& v=velocity[k];
            const auto& w=rate[k];
            const int i=P.side[k]; // centre, left, right coefficient sets
            const int first=6+2*(std::max(k-1,0)/2);
            Eigen::Vector2d eta=Eigen::Vector2d::Zero();
            for(int j=0;j<2&&first+j<P.n;j++)eta[j]=x[first+j];
            constexpr double deg=3.14159265358979323846/180;
            auto raw=pwm+5*k;
            double l=-(raw[0]-1500)*(25./400)*deg,r=(raw[1]-1500)*(25./400)*deg;
            double e=(raw[2]-1500)*.090909*deg,th=std::max(0.,std::min(1.,(raw[3]-1500)/500.));
            F[6*k]+=T0[i]+KTau[i]*(th-Tau0[i])+KU[i]*(v[0]-U0[i]);
            double speed=v.norm();
            if(speed<MinSpeed)continue;
            double a=std::max(-MaxAbsAlpha,std::min(MaxAbsAlpha,atan2(v[2],v[0])));
            double beta=asin(std::max(-1.,std::min(1.,v[1]/speed)));
            double p=w[0]*(b/2)/speed,q=w[1]*(c/2)/speed,y=w[2]*(b/2)/speed;
            double lift=kappaL[i]*(CL0+CLalpha*a)+CLq*q+CLde*e+CLdaL*l+CLdaR*r;
            double drag=CD0+CDalpha*a+CDalpha2*a*a+deltaCD[i]+CDdaL*l+CDdaR*r+CDdaL2*l*l+CDdaR2*r*r+CDde*e+CDde2*e*e;
            double side=CYbeta*beta+CYp*p+CYr*y+CYdaL*l+CYdaR*r+CY0[i]+CYeta.row(i).dot(eta);
            double roll=Clbeta*beta+Clp*p+Clr*y+kappaAL[i]*CldaL*l+kappaAR[i]*CldaR*r+Cl0[i];
            double pitch=Cm0+Cmalpha*a+Cmq*q+Cmde*e+CmdaL*l+CmdaR*r;
            double yaw=Cnbeta*beta+Cnp*p+Cnr*y+CndaL*l+CndaR*r+Cn0[i];
            Vec6 loads; loads<<lift*sin(a)-drag*cos(a),side,-lift*cos(a)-drag*sin(a),b*roll,c*pitch,b*yaw;
            F.segment<6>(6*k)+=.5*rho*speed*speed*S*loads;
        }
        rhs(x,F,P,W,dx);
    }
};
