#define S_FUNCTION_NAME fleet_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "fleet_model.hpp"

struct Fleet : Model {
    Vec x,k1,k2,k3,k4;
    int steps=0;
    double ms=0;
    explicit Fleet(const mxArray* input):Model(input),x(mbmat::doubles(input,"X03",2*P.n)),
        k1(x.size()),k2(x.size()),k3(x.size()),k4(x.size()){}
    void advance(const uint16_T* pwm){
        const auto t=std::chrono::steady_clock::now();
        derivative(x,pwm,k1);
        derivative(x+.001*k1,pwm,k2);
        derivative(x+.001*k2,pwm,k3);
        derivative(x+.002*k3,pwm,k4);
        x+=(.002/6)*(k1+2*k2+2*k3+k4);
        require(x.allFinite(),"Nonfinite multibody state");
        ++steps;
        ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
    }
};
static void mdlInitializeSizes(SimStruct* S){
    ssSetNumSFcnParams(S,2);
    if(ssGetSFcnParamsCount(S)!=2)return;
    const auto* count=ssGetSFcnParam(S,1);
    if(!mxIsDouble(count)||mxIsComplex(count)||mxGetNumberOfElements(count)!=1||
        !(mxGetScalar(count)>=1&&mxGetScalar(count)<=7&&mxGetScalar(count)==floor(mxGetScalar(count)))){
        ssSetErrorStatus(S,"Invalid aircraft count");return;
    }
    const int n=int(mxGetScalar(count));
    if(!ssSetNumInputPorts(S,2)||!ssSetNumOutputPorts(S,3))return;
    for(int i=0;i<2;i++){
        ssSetSFcnParamTunable(S,i,SS_PRM_NOT_TUNABLE);
        ssSetInputPortWidth(S,i,i?1:5*n);
        ssSetInputPortDataType(S,i,i?SS_BOOLEAN:SS_UINT16);
        ssSetInputPortRequiredContiguous(S,i,1);
        ssSetInputPortDirectFeedThrough(S,i,0);
    }
    ssSetOutputPortWidth(S,0,7*n);
    ssSetOutputPortWidth(S,1,3);
    ssSetOutputPortWidth(S,2,2*(5+n));
    ssSetNumPWork(S,1);ssSetNumSampleTimes(S,1);
    ssSetOperatingPointCompliance(S,DISALLOW_OPERATING_POINT);
}
static void mdlInitializeSampleTimes(SimStruct* S){
    ssSetSampleTime(S,0,.002);ssSetOffsetTime(S,0,0);
}
#define MDL_START
static void mdlStart(SimStruct* S){
    try{
        auto* f=new Fleet(ssGetSFcnParam(S,0));
        if(5*f->P.N!=ssGetInputPortWidth(S,0)){
            delete f;ssSetErrorStatus(S,"Multibody count mismatch");return;
        }
        ssSetPWorkValue(S,0,f);
    }catch(const std::exception& e){
        mexPrintf("%s\\n",e.what());ssSetErrorStatus(S,"Multibody initialization failed");
    }
}
static void mdlOutputs(SimStruct* S,int_T){
    Fleet& f=*static_cast<Fleet*>(ssGetPWorkValue(S,0));
    f.observe(f.x,ssGetOutputPortRealSignal(S,0));
    double* diag=ssGetOutputPortRealSignal(S,1);
    diag[0]=f.steps;diag[1]=f.ms;diag[2]=0;
    std::copy(f.x.data(),f.x.data()+f.x.size(),ssGetOutputPortRealSignal(S,2));
}
#define MDL_UPDATE
static void mdlUpdate(SimStruct* S,int_T){
    if(!*static_cast<const boolean_T*>(ssGetInputPortSignal(S,1)))return;
    Fleet& f=*static_cast<Fleet*>(ssGetPWorkValue(S,0));
    try{
        require(f.steps==int(std::llround(ssGetT(S)/.002)),"Step mismatch");
        f.advance(static_cast<const uint16_T*>(ssGetInputPortSignal(S,0)));
    }catch(const std::exception& e){
        mexPrintf("%s\\n",e.what());ssSetErrorStatus(S,"Multibody step failed");
    }
}
static void mdlTerminate(SimStruct* S){
    auto* f=static_cast<Fleet*>(ssGetPWorkValue(S,0));
    if(!f)return;
    mxArray* final=mxCreateDoubleMatrix(1+f->x.size(),1,mxREAL);
    *mxGetDoubles(final)=f->steps;
    std::copy(f->x.data(),f->x.data()+f->x.size(),mxGetDoubles(final)+1);
    mexPutVariable("base","FleetFinal",final);
    mxArray* wire=mxCreateDoubleMatrix(7*f->P.N,1,mxREAL);
    f->observe(f->x,mxGetDoubles(wire));
    mexPutVariable("base","FleetFinalWire",wire);
    mxDestroyArray(wire);mxDestroyArray(final);
    delete f;ssSetPWorkValue(S,0,nullptr);
}
#include "simulink.c"
