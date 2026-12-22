#include "TonyAircraft.h"
namespace tony {
void TonyAircraft::geometry(){
    const int wings=4*count;
    std::vector<V3> grid(ng);
    for(int i=0;i<=wings;i++)grid[i]=V3(.375*(i-2*count),0,0);
    std::vector<std::pair<int,int>> ends(ne);
    for(int e=0;e<wings;e++)ends[e]={e,e+1};
    for(int i=0;i<count;i++){
        int t=wings+1+6*i;
        double x=grid[engine(i)].x();
        grid[t]={x,-.75,0};grid[t+1]={x-.15,-.75,0};grid[t+2]={x+.15,-.75,0};
        grid[t+3]={x,-.85,0};grid[t+4]={x,-.85,.12};grid[t+5]={x,-.85,-.12};
        int e=wings+4*i;
        ends[e]={t+1,t}; ends[e+1]={t,t+2};
        ends[e+2]={t+3,t+4}; ends[e+3]={t+5,t+3};
        ends[2*wings+2*i]={engine(i),t}; ends[2*wings+2*i+1]={t,t+3};
    }
    std::vector<bool> found(ng);
    for(int i=0;i<ng;i++){
        require((xyz[i]-grid[i]).norm()<1e-12,"Grid coordinate");
        double m=(i<wings&&i%4==2)?.4:0;
        require(mass[i](0,0)==m,"Point mass");
        xyz[i]=grid[i];
    }
    for(int e=0;e<ne;e++){
        auto& b=beams[e];auto [i,j]=ends[e];
        require(i==b.node[0]&&j==b.node[1],"Connectivity");
        R t;t.col(0)=(grid[j]-grid[i]).normalized();
        t.col(1)=e>=2*wings?V3::UnitX():V3::UnitY();
        t.col(2)=t.col(0).cross(t.col(1)).normalized();
        for(int k=0;k<2;k++){
            int v=b.node[k];
            if(!found[v]){
                require((frame[v]-t).norm()<1e-12,"Node frame");
                frame[v]=t;found[v]=true;
            }
            B tr=twice(frame[v].transpose()*t);
            require((tr-b.T[k]).norm()<1e-12,"Beam frame");
            b.T[k]=tr;
        }
        V6 m,c;
        if(e<wings){
            m<<.2,.2,.2,4.865e-4,4.3785e-4,4.865e-5;
            // 实测主翼刚度 (N·m²)。梁局部 x 沿翼展，y 沿弦向，C 为截面柔度。
            constexpr double GJ=70., EIy=40., EIz=200.;
            c<<1e-9,1e-9,1e-9,1./GJ,1./EIy,1./EIz;
        }else if(e<2*wings){
            m<<.1,.1,.1,4.865e-4/8,4.3785e-4/8,4.865e-5/8;
            c<<1e-9,1e-9,1e-9,.01,.005,.0005;
        }else{
            m<<.01,.01,.01,3.1416e-5,1.57e-5,1.57e-5;
            c.setConstant(1e-9);
        }
        B M=m.asDiagonal(),C=c.asDiagonal();
        require((M-b.mass).norm()<1e-12&&(C-b.C).norm()<1e-12,"Section");
        b.mass=M;b.C=C;
    }
}
}
