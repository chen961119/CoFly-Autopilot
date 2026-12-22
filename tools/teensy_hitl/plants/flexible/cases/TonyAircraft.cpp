#include "TonyAircraft.h"
#include <fstream>
namespace tony {
TonyAircraft::TonyAircraft(const std::string& path){
    std::ifstream file(path,std::ios::binary);
    auto read=[&](double* p,int n){
        require(bool(file.read(reinterpret_cast<char*>(p),8*n)),"Missing/truncated Tony case");
        require(Map<V>(p,n).allFinite(),"Nonfinite case data");
    };
    double h[10]; read(h,10);
    count=int(h[0]);ng=int(h[1]);ne=int(h[2]);density=h[3];rho=h[4];tolerance=h[5];limit=int(h[6]);
    trimThrust=h[7];trimAngle=h[8];maxThrust=h[9];
    require((count==3||count==5)&&ne==10*count&&ng==ne+1&&rho==.3&&limit==100&&tolerance==1e-9,"Invalid case or missing strips");
    mid=engine(count/2);n=12*ng+6*ne;
    xyz.resize(ng);frame.resize(ng);mass.resize(ng,B::Zero());
    for(auto& x:xyz)read(x.data(),3);
    for(auto& t:frame)read(t.data(),9);
    for(auto& m:mass){double point;read(&point,1);m.topLeftCorner<3,3>()=point*R::Identity();}
    beams.resize(ne);
    for(auto& b:beams){
        double row[13];read(row,13);
        b.length=row[2];b.foil={row[3],row[4],row[5],row[6],row[7],row[8],row[9],row[10],int(row[11])-1,int(row[12])-1};
        for(int k=0;k<2;k++){
            int i=b.node[k]=int(row[k])-1;
            require(i>=0&&i<ng,"Invalid incidence");
            R t; read(t.data(),9); b.T[k]=twice(t);
        }
        require(std::abs((xyz[b.node[0]]-xyz[b.node[1]]).norm()-b.length)<1e-12,"Beam geometry");
        auto f=b.foil;
        if(f.group>=0){
            require(f.node>=0&&f.node<ng&&f.group<3*count,"Invalid strip");
            b.deflect=twice(frame[f.node].transpose()*frame[b.node[0]])*b.T[0];
        }
        read(b.mass.data(),36);read(b.C.data(),36);read(b.D.data(),36);
        require(b.D.isZero(0),"These cases require zero material damping");
    }
    geometry();
    simpleFEM();
    V raw(n); read(raw.data(),n);x0=pack(raw);read(raw.data(),n);dx0=pack(raw);
    require(file.peek()==EOF,"Invalid case length");
}
int TonyAircraft::external(int j)const {
    int a=6*(ng+ne),i=j-a;
    return j<a?j:a+i/6*3+i%3+(i%6>=3?3*ng:0);
}
V TonyAircraft::pack(const V& src)const {
    V result(n);for(int i=0;i<n;i++)result[i]=src[external(i)];return result;
}
V TonyAircraft::unpack(const V& src)const {
    V result(n);for(int i=0;i<n;i++)result[external(i)]=src[i];return result;
}
}
