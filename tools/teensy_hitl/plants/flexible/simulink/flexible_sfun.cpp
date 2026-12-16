#define S_FUNCTION_NAME flexible_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "../Actuator.h"
using tony::Loop;
static void mdlInitializeSizes(SimStruct* S){
    int params=ssGetSFcnParamsCount(S);
    if(params!=2&&params!=3){ssSetErrorStatus(S,"flexible expects case, slope and optional count");return;}
    ssSetNumSFcnParams(S,params);
    int count=3;
    if(params==3){
        const mxArray* value=ssGetSFcnParam(S,2);
        if(!mxIsDouble(value)||mxIsComplex(value)||mxGetNumberOfElements(value)!=1||
            (mxGetScalar(value)!=3&&mxGetScalar(value)!=5)){
            ssSetErrorStatus(S,"flexible supports 3 or 5 aircraft");return;
        }
        count=int(mxGetScalar(value));
        ssSetSFcnParamTunable(S,2,SS_PRM_NOT_TUNABLE);
    }
    if(!ssSetNumInputPorts(S,2)||!ssSetNumOutputPorts(S,5))return;
    for(int i=0;i<2;i++){
        ssSetSFcnParamTunable(S,i,SS_PRM_NOT_TUNABLE);
        ssSetInputPortWidth(S,i,i?1:5*count);
        ssSetInputPortDataType(S,i,i?SS_BOOLEAN:SS_UINT16);
        ssSetInputPortRequiredContiguous(S,i,1);
        ssSetInputPortDirectFeedThrough(S,i,0);
    }
    const int widths[]={7*count,3,4*count,3*(4*count+1),60*count};
    for(int i=0;i<5;i++){
        ssSetOutputPortWidth(S,i,widths[i]);
        ssSetOutputPortDataType(S,i,SS_DOUBLE);
    }
    ssSetNumPWork(S,1);ssSetNumSampleTimes(S,1);
    ssSetOperatingPointCompliance(S,DISALLOW_OPERATING_POINT);
}
static void mdlInitializeSampleTimes(SimStruct* S){
    ssSetSampleTime(S,0,Loop::period);ssSetOffsetTime(S,0,0);
}
#define MDL_START
static void mdlStart(SimStruct* S){
    char* file=mxArrayToString(ssGetSFcnParam(S,0));
    try{
        tony::require(file,"Bad flexible path");
        auto *loop=new Loop(file,mxGetScalar(ssGetSFcnParam(S,1)));
        if(5*loop->a.count!=ssGetInputPortWidth(S,0)){
            delete loop; ssSetErrorStatus(S,"flexible case does not match aircraft count");
        }else ssSetPWorkValue(S,0,loop);
    }catch(const std::exception& e){
        mexPrintf("%s\n",e.what());ssSetErrorStatus(S,"flexible initialization failed");
    }
    mxFree(file);
}
static void mdlOutputs(SimStruct* S,int_T){
    Loop& ctx=*static_cast<Loop*>(ssGetPWorkValue(S,0));
    ctx.observe(ssGetOutputPortRealSignal(S,0));
    // Read only committed state. The seven values per aircraft is unchanged.
    double* actuator=ssGetOutputPortRealSignal(S,2);
    const int count=ctx.a.count;
    for(int j=0;j<count;j++){
        tony::Map<tony::V3>(actuator+3*j)=ctx.u.angle.segment<3>(3*ctx.a.engineOrder(j))*(180/std::acos(-1.));
        actuator[3*count+j]=ctx.u.thrust[ctx.a.engineOrder(j)];
    }
    // Motion relative to A's wing centre, expressed in A's structural
    // coordinates (right, forward, up). Remove rigid translation and rotation.
    const auto& a=ctx.a;
    const auto& x=ctx.s.x;
    const int root=6*a.pose(a.mid);
    const tony::R local=tony::lbs*tony::rotation(x.segment<3>(root)).transpose();
    double* wing=ssGetOutputPortRealSignal(S,3);
    for(int i=0;i<=4*count;i++){
        tony::Map<tony::V3>(wing+3*i)=local*(x.segment<3>(6*a.pose(i)+3)-x.segment<3>(root+3))
                                      -(a.xyz[i]-a.xyz[a.mid]);
    }
    // Full q2 in beam-local coordinates, [Fx,Fy,Fz,Mx,My,Mz] per element.
    tony::Map<tony::V>(ssGetOutputPortRealSignal(S,4),6*a.ne)=x.segment(6*a.ng,6*a.ne);
    double* diag=ssGetOutputPortRealSignal(S,1);
    diag[0]=ctx.s.steps;diag[1]=ctx.stepMs;diag[2]=ctx.s.iterations;
}
#define MDL_UPDATE
static void mdlUpdate(SimStruct* S,int_T){
    if(!*static_cast<const boolean_T*>(ssGetInputPortSignal(S,1)))return;
    Loop& ctx=*static_cast<Loop*>(ssGetPWorkValue(S,0));
    try{
        ctx.advance(int(std::llround(ssGetT(S)/Loop::period)),static_cast<const uint16_T*>(ssGetInputPortSignal(S,0)));
    }catch(const std::exception& e){
        mexPrintf("%s\n",e.what());ssSetErrorStatus(S,"flexible step failed");
    }
}
static void mdlTerminate(SimStruct* S){
    auto* ctx=static_cast<Loop*>(ssGetPWorkValue(S,0));
    if(!ctx)return;
    int n=ctx->a.n;
    mxArray* final=mxCreateDoubleMatrix(2*n+1,1,mxREAL);
    double* data=mxGetDoubles(final);
    data[0]=ctx->s.steps;
    tony::Map<tony::V>(data+1,n)=ctx->a.unpack(ctx->s.x);
    tony::Map<tony::V>(data+1+n,n)=ctx->a.unpack(ctx->s.dx);
    mexPutVariable("base","FlexibleFinal",final);
    mxArray* wire=mxCreateDoubleMatrix(7*ctx->a.count,1,mxREAL);
    ctx->observe(mxGetDoubles(wire));
    mexPutVariable("base","FlexibleFinalWire",wire);
    mxDestroyArray(wire);
    mxDestroyArray(final);
    delete ctx;ssSetPWorkValue(S,0,nullptr);
}
#include "simulink.c"
