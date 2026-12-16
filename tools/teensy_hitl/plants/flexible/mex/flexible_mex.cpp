#include "mex.h"
#include "../Actuator.h"
using namespace tony;
static std::string filename(const mxArray* src){
    char* value=mxArrayToString(src);require(value,"Case file expected");
    std::string file(value);mxFree(value);return file;
}
static double* matrix(mxArray*& out,int rows,int cols){
    out=mxCreateDoubleMatrix(rows,cols,mxREAL);return mxGetDoubles(out);
}
void mexFunction(int nout,mxArray** out,int nin,const mxArray** in){
    try{
        require(nin==3&&nout==3&&mxIsChar(in[0])&&mxGetNumberOfElements(in[2])==1,"Use [y,state,t]=flexible_mex(casefile,inputs,parameter)");
        int n=int(mxGetN(in[1]));
        double param=mxGetScalar(in[2]);
        require(!mxIsComplex(in[1])&&!mxIsSparse(in[1])&&mxGetNumberOfDimensions(in[1])==2,"Full real matrix expected");
        if(mxIsUint16(in[1])){
            Loop loop(filename(in[0]),param);
            int count=loop.a.count;
            require(mxGetM(in[1])==5*count,"Expected five PWM channels per aircraft");
            double* wire=matrix(out[0],7*count,n+1);
            double* state=matrix(out[1],loop.a.n*2,1);
            double* times=matrix(out[2],1,n);
            loop.observe(wire);
            for(int k=0;k<n;k++){
                loop.advance(k,mxGetUint16s(in[1])+5*count*k);
                times[k]=loop.stepMs;
                loop.observe(wire+7*count*(k+1));
            }
            Map<V>(state,loop.a.n)=loop.a.unpack(loop.s.x);
            Map<V>(state+loop.a.n,loop.a.n)=loop.a.unpack(loop.s.dx);
        }else{
            TonyAircraft a(filename(in[0])); Stepper s(a);Input u(a);
            int rows=4*a.count+18*a.ng;
            require(mxIsDouble(in[1])&&mxGetM(in[1])==rows,"Physical input size");
            double* y=matrix(out[0],7*a.ng,n);
            double* state=matrix(out[1],2*a.n,n);
            double* times=matrix(out[2],1,n);
            for(int k=0;k<n;k++){
                const double* src=mxGetDoubles(in[1])+k*rows;
                for(V* v:{&u.angle,&u.thrust,&u.follower,&u.fixed,&u.gust}){
                    *v=Map<const V>(src,v->size());src+=v->size();
                }
                auto start=Clock::now();
                require(s.step(u,param),"Physical step non-convergence");
                times[k]=ms(start);
                s.eq.observe(s.x,u,y+7*a.ng*k,false);
                Map<V>(state+2*k*a.n,a.n)=a.unpack(s.x);
                Map<V>(state+(2*k+1)*a.n,a.n)=a.unpack(s.dx);
            }
        }
    }catch(const std::exception& e){mexErrMsgIdAndTxt("CoFly:Tony","%s",e.what());}
}
