#pragma once
// 仅 MATLAB MEX / S-Function 包装层使用的结构体适配器。
// 重要：MATLAB P 的索引从 1 起，CPP 索引从 0 起；物理枚举 side/mode 不改变。
// 原 MATLAB 的 config/ 在初始化阶段执行；这里不重写 config/。
#include "multibody_types.hpp"
#include "mex.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace mbmat {
inline const mxArray* field(const mxArray* st, const char* name) {
    if(!mxIsStruct(st) || mxGetNumberOfElements(st)!=1)
        throw std::invalid_argument("P must be a scalar MATLAB struct");
    const mxArray* x=mxGetField(st,0,name);
    if(!x) throw std::invalid_argument(std::string("Missing P.")+name);
    return x;
}
inline double numericAt(const mxArray* x, mwIndex k) {
    if(mxIsComplex(x) || mxIsSparse(x))
        throw std::invalid_argument("Complex or sparse parameter field is not supported");
    if(mxIsDouble(x)) return static_cast<const double*>(mxGetData(x))[k];
    if(mxIsInt32(x)) return static_cast<const std::int32_t*>(mxGetData(x))[k];
    throw std::invalid_argument("Parameter fields must use double or int32");
}
inline int integerAt(const mxArray* x,mwIndex k) {
    double y=numericAt(x,k);
    if(!std::isfinite(y) || std::floor(y)!=y || std::abs(y)>1.0e8)
        throw std::invalid_argument("Integer field contains invalid value");
    return static_cast<int>(y);
}
inline int scalarInt(const mxArray* st,const char* name) {
    const mxArray* x=field(st,name);
    if(mxGetNumberOfElements(x)!=1) throw std::invalid_argument(std::string("P.")+name+" must be scalar");
    return integerAt(x,0);
}
inline std::vector<int> ints(const mxArray* st,const char* name,int len,bool oneBased=false) {
    const mxArray* x=field(st,name);
    if(static_cast<int>(mxGetNumberOfElements(x))!=len)
        throw std::invalid_argument(std::string("Wrong length for P.")+name);
    std::vector<int> v(len);
    for(int i=0;i<len;++i) v[i]=integerAt(x,i)-(oneBased?1:0);
    return v;
}
inline mb::Vec doubles(const mxArray* st,const char* name,int len) {
    const mxArray* x=field(st,name);
    if(!mxIsDouble(x) || mxIsComplex(x) || mxIsSparse(x) ||
       static_cast<int>(mxGetNumberOfElements(x))!=len)
        throw std::invalid_argument(std::string("P.")+name+" must be double with prescribed length");
    return Eigen::Map<const mb::Vec>(static_cast<const double*>(mxGetData(x)),len);
}
inline mb::Mat matrix(const mxArray* st,const char* name,int rows,int cols) {
    const mxArray* x=field(st,name);
    if(!mxIsDouble(x) || mxIsComplex(x) || mxIsSparse(x) ||
       static_cast<int>(mxGetM(x))!=rows || static_cast<int>(mxGetN(x))!=cols)
        throw std::invalid_argument(std::string("P.")+name+" matrix shape/type mismatch");
    return Eigen::Map<const mb::Mat>(static_cast<const double*>(mxGetData(x)),rows,cols);
}
inline mb::Parameters readParameters(const mxArray* a) {
    mb::Parameters P;
    P.N=scalarInt(a,"N"); P.m=scalarInt(a,"m"); P.n=scalarInt(a,"n");
    if(P.N<1 || P.N>10000 || P.m<0 || P.m>20000 || P.n!=6+P.m)
        throw std::invalid_argument("N/m/n out of bounds or inconsistent");
    P.parent=ints(a,"parent",P.N,true); // root MATLAB 0 -> CPP -1
    P.side=ints(a,"side",P.N,false);     // 物理枚举不能减1
    P.mode=ints(a,"mode",P.N,false);
    P.dof=ints(a,"dof",P.N,false);
    P.joint_start=ints(a,"joint_start",P.N,true); // root 0 -> -1
    P.active_axis=ints(a,"active_axis",P.m,true);
    {
        mb::Vec masses=doubles(a,"mass",P.N);
        P.mass.resize(P.N);
        for(int i=0;i<P.N;++i) P.mass[i]=masses(i);
    }
    const mxArray* inertia=field(a,"inertia");
    if(!mxIsDouble(inertia) || mxIsComplex(inertia) || mxIsSparse(inertia) ||
       static_cast<int>(mxGetNumberOfElements(inertia))!=9*P.N ||
       static_cast<int>(mxGetDimensions(inertia)[0])!=3 ||
       static_cast<int>(mxGetDimensions(inertia)[1])!=3)
        throw std::invalid_argument("P.inertia must be 3x3xN double");
    P.inertia.resize(P.N);
    const double* ptr=static_cast<const double*>(mxGetData(inertia));
    for(int i=0;i<P.N;++i)
        P.inertia[i]=Eigen::Map<const mb::Mat3>(ptr+9*i);
    P.r_parent=matrix(a,"r_parent",3,P.N);
    P.r_child=matrix(a,"r_child",3,P.N);
    P.Mblk=matrix(a,"Mblk",6*P.N,6*P.N);
    P.k_full=doubles(a,"k_full",2*(P.N-1));
    P.eta0_full=doubles(a,"eta0_full",2*(P.N-1));
    P.gNED=doubles(a,"gNED",3);
    P.validate();
    return P;
}
inline mb::Vec readVector(const mxArray* a,int len,const char* name) {
    if(!mxIsDouble(a) || mxIsComplex(a) || mxIsSparse(a) ||
       static_cast<int>(mxGetNumberOfElements(a))!=len)
        throw std::invalid_argument(std::string(name)+" must be real double vector of correct length");
    return Eigen::Map<const mb::Vec>(static_cast<const double*>(mxGetData(a)),len);
}
inline mxArray* toMx(const mb::Mat& A) {
    mxArray* x=mxCreateDoubleMatrix(A.rows(),A.cols(),mxREAL);
    std::copy(A.data(),A.data()+A.size(),static_cast<double*>(mxGetData(x)));
    return x;
}
inline mxArray* toMx(const mb::Vec& v) {
    mxArray* x=mxCreateDoubleMatrix(v.size(),1,mxREAL);
    std::copy(v.data(),v.data()+v.size(),static_cast<double*>(mxGetData(x)));
    return x;
}
inline mxArray* toMx(const std::vector<mb::Mat3>& v) {
    const mwSize dims[3]={3,3,static_cast<mwSize>(v.size())};
    mxArray* x=mxCreateNumericArray(3,dims,mxDOUBLE_CLASS,mxREAL);
    double* out=static_cast<double*>(mxGetData(x));
    for(size_t i=0;i<v.size();++i)
        std::copy(v[i].data(),v[i].data()+9,out+9*i);
    return x;
}
inline mxArray* toMxTensor(const std::vector<mb::Mat>& v,int rows,int cols) {
    const mwSize dims[3]={static_cast<mwSize>(rows),static_cast<mwSize>(cols),static_cast<mwSize>(v.size())};
    mxArray* x=mxCreateNumericArray(3,dims,mxDOUBLE_CLASS,mxREAL);
    double* out=static_cast<double*>(mxGetData(x));
    for(size_t i=0;i<v.size();++i)
        std::copy(v[i].data(),v[i].data()+v[i].size(),out+i*rows*cols);
    return x;
}
inline mxArray* toMxScalar(double a) { return mxCreateDoubleScalar(a); }
inline mxArray* makeTerms(const mb::Terms& t,const mb::Parameters& P) {
    const char* mapNames[]={"T_local","T_abs","J","G","A","J_eta","G_eta","A_eta","Adot"};
    mxArray* maps=mxCreateStructMatrix(1,1,9,mapNames);
    mxSetField(maps,0,"T_local",toMx(t.maps.T_local));
    mxSetField(maps,0,"T_abs",toMx(t.maps.T_abs));
    mxSetField(maps,0,"J",toMx(t.maps.J));
    mxSetField(maps,0,"G",toMx(t.maps.G));
    mxSetField(maps,0,"A",toMx(t.maps.A));
    mxSetField(maps,0,"J_eta",toMxTensor(t.maps.J_eta,6*P.N,3*P.N+3));
    mxSetField(maps,0,"G_eta",toMxTensor(t.maps.G_eta,3*P.N+3,P.n));
    mxSetField(maps,0,"A_eta",toMxTensor(t.maps.A_eta,6*P.N,P.n));
    mxSetField(maps,0,"Adot",toMx(t.maps.Adot));
    const char* names[]={"Maps","B","H","M","Mdot","Tq","Vs_q","Vs","Fg","Fb","Q","rhs","qdot","wdot"};
    mxArray* root=mxCreateStructMatrix(1,1,14,names);
    mxSetField(root,0,"Maps",maps);
    mxSetField(root,0,"B",toMx(t.B));
    mxSetField(root,0,"H",toMx(t.H));
    mxSetField(root,0,"M",toMx(t.M));
    mxSetField(root,0,"Mdot",toMx(t.Mdot));
    mxSetField(root,0,"Tq",toMx(t.Tq));
    mxSetField(root,0,"Vs_q",toMx(t.Vs_q));
    mxSetField(root,0,"Vs",toMxScalar(t.Vs));
    mxSetField(root,0,"Fg",toMx(t.Fg));
    mxSetField(root,0,"Fb",toMx(t.Fb));
    mxSetField(root,0,"Q",toMx(t.Q));
    mxSetField(root,0,"rhs",toMx(t.rhs));
    mxSetField(root,0,"qdot",toMx(t.qdot));
    mxSetField(root,0,"wdot",toMx(t.wdot));
    return root;
}
} // namespace mbmat
