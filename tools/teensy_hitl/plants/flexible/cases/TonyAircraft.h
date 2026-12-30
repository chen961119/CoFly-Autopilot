#pragma once
#include "../Function/Math.h"
#include <string>
namespace tony {
struct Foil {
    double cl,cd,cm,cla,cle,cme,a,b;
    int group,node;
};
struct Beam {
    int node[2]; double length; Foil foil;
    B T[2],mass,C,D,deflect;
};
struct TonyAircraft {
    int count,ng,ne,n,mid;
    double density,rho,tolerance,trimThrust,trimAngle,maxThrust;
    int limit;
    std::vector<V3> xyz;
    std::vector<R> frame;
    std::vector<Beam> beams;
    std::vector<B> mass;
    std::vector<int> parent,edge,order;
    V x0,dx0;
    explicit TonyAircraft(const std::string& file);
    void geometry();
    void simpleFEM();
    void redistributeMass(double tailDeltaKg, double centerInertia);
    int pose(int i)const{return ng+ne+i;}
    // A,B,C,D,E -> centre, left, right, outer left, outer right.
    int engineOrder(int board)const{return count/2+(board%2?-(board+1)/2:board/2);}
    int engine(int i)const{return 2+4*i;}
    V pack(const V&)const;
    V unpack(const V&)const;
    int external(int j)const;
};
struct Input {
    V angle, thrust, follower, fixed, gust;
    explicit Input(const TonyAircraft& a):angle(V::Constant(3*a.count,a.trimAngle)),
        thrust(V::Constant(a.count,a.trimThrust)),follower(V::Zero(a.ng*6)),fixed(follower),gust(follower){
        for(int i=0;i<a.ng;i++)fixed(6*i+2)=9.8*a.mass[i](0,0);
    }
};
}
