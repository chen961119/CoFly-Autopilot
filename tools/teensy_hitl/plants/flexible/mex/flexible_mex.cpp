#include "mex.h"
#include "../Actuator.h"
#include "../../surface_mapping.h"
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
        require((nin==2||nin==3)&&nout==3&&mxIsChar(in[0]),
                "Use [y,state,t]=flexible_mex(casefile,commands) or flexible_mex(casefile,physicalInputs,dt)");
        int n=int(mxGetN(in[1]));
        require(!mxIsComplex(in[1])&&!mxIsSparse(in[1])&&mxGetNumberOfDimensions(in[1])==2,"Full real matrix expected");
        const bool mock=mxIsUint16(in[1]);
        if(mock || (mxIsDouble(in[1]) && (mxGetM(in[1])==12 || mxGetM(in[1])==20))){
            require(nin==2,"Actuator replay expects only casefile and commands");
            Loop loop(filename(in[0]));
            int count=loop.a.count;
            require(mxGetM(in[1])==(mock?5:4)*count,"Invalid aircraft count for actuator replay");
            // Legacy standalone replay uses the mock profile. For calibrated
            // flight logs replay the physical model input (4*n doubles) below.
            const double travel[]={12.,24.,20.,20.};
            double* wire=matrix(out[0],7*count,n+1);
            double* state=matrix(out[1],loop.a.n*2,1);
            double* times=matrix(out[2],1,n);
            loop.observe(wire);
            for(int k=0;k<n;k++){
                if(mock){
                    const auto* raw=mxGetUint16s(in[1])+5*count*k;
                    double cmd[20]{}, inputs[20]{};
                    for(int b=0;b<count;++b){
                        for(int i=0;i<5;++i){
                            const auto pulse=raw[5*b+i];
                            require(pulse>=1000 && pulse<=2000,"Invalid mock PWM");
                            if(i<4)cmd[i*count+b]=cofly_pwm_command(pulse,i==0,1000.,1500.,2000.,0,i==3);
                        }
                    }
                    cofly_surface_angles(cmd,count,travel,inputs);
                    loop.advance(k,inputs);
                }else{
                    const double* inputs=mxGetDoubles(in[1])+4*count*k;
                    require(Map<const V>(inputs,4*count).allFinite(),"Invalid actuator targets");
                    loop.advance(k,inputs);
                }
                times[k]=loop.stepMs;
                loop.observe(wire+7*count*(k+1));
            }
            Map<V>(state,loop.a.n)=loop.a.unpack(loop.s.x);
            Map<V>(state+loop.a.n,loop.a.n)=loop.a.unpack(loop.s.dx);
        }else{
            require(nin==3&&mxIsDouble(in[2])&&!mxIsComplex(in[2])&&mxGetNumberOfElements(in[2])==1,
                    "Physical input replay requires a time step in seconds");
            const double dt=mxGetScalar(in[2]);
            require(std::isfinite(dt)&&dt>0,"Invalid physical time step");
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
                require(s.step(u,dt),"Physical step non-convergence");
                times[k]=ms(start);
                s.eq.observe(s.x,u,y+7*a.ng*k,false);
                Map<V>(state+2*k*a.n,a.n)=a.unpack(s.x);
                Map<V>(state+(2*k+1)*a.n,a.n)=a.unpack(s.dx);
            }
        }
    }catch(const std::exception& e){mexErrMsgIdAndTxt("CoFly:Tony","%s",e.what());}
}
