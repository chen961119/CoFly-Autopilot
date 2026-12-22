#pragma once
#include "../cases/TonyAircraft.h"
#include <fstream>
#include <algorithm>
namespace tony {
struct WindInput {
    V x,y;
    M values;
    explicit WindInput(std::istream& f){
        double n[2];f.read((char*)n,sizeof n);
        require(f&&n[0]>=2&&n[0]<=4096&&n[1]>=2&&n[1]<=4096,"Bad wind grid");
        x.resize(int(n[0]));y.resize(int(n[1]));values.resize(x.size(),y.size());
        for(auto v:{&x,&y}){
            f.read((char*)v->data(),v->size()*8);
            for(int i=1;i<v->size();i++)require((*v)[i]>(*v)[i-1],"Wind grid order");
        }
        f.read((char*)values.data(),values.size()*8);
        require(f&&values.allFinite(),"Wind grid values");
    }
    static int interval(const V& axis,double p){
        return std::clamp<int>(int(std::upper_bound(axis.data(),axis.data()+axis.size(),p)-axis.data())-1,0,int(axis.size())-2);
    }
    double at(double north,double east)const{
        int i=interval(x,north),j=interval(y,east);
        // Clamp the cell, not the weights. Extrapolation is linear too.
        double u=(north-x[i])/(x[i+1]-x[i]),v=(east-y[j])/(y[j+1]-y[j]);
        return (1-v)*((1-u)*values(i,j)+u*values(i+1,j))+v*((1-u)*values(i,j+1)+u*values(i+1,j+1));
    }
    void apply(const TonyAircraft& a,const V& state,Input& u,double bias=0)const{
        for(int i=0;i<a.ng;i++){
            int r=6*a.pose(i)+3;
            u.gust[6*i+2]=at(state[r],state[r+1])+bias;
        }
    }
};
}
