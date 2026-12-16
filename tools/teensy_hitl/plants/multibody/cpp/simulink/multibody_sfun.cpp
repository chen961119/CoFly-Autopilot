// Level-2 C MEX S-Function（C++ 编译），只负责桥接共享 C++ 核心。
// 用法：S-Function 模块 S-function name = multibody_sfun；参数 = P。
// 输入端口1：x(2n)；端口2：Finput(6N)；输出端口1：dx(2n)。
// 保留外部 Integrator；本模块不自带离散/连续状态，不修改积分器。
#define S_FUNCTION_NAME multibody_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "multibody_core.hpp"
#include "matlab_parameters.hpp"
#include <memory>
#include <stdexcept>
#include <string>

struct MBContext {
    mb::Parameters P;
    mb::Workspace W;
    explicit MBContext(mb::Parameters p):P(std::move(p)),W(P){}
};

static int32_T mbGetInt(const mxArray* p,const char* name) {
    const mxArray* value=mxGetField(p,0,name);
    if(!value || mxGetNumberOfElements(value)!=1) return -1;
    if(mxIsInt32(value)) return *static_cast<const int32_T*>(mxGetData(value));
    if(mxIsDouble(value)) return static_cast<int32_T>(mxGetScalar(value));
    return -1;
}

static void mdlInitializeSizes(SimStruct* S) {
    ssSetNumSFcnParams(S,1);
    if(ssGetNumSFcnParams(S)!=ssGetSFcnParamsCount(S)) return;
    // N/m/n 由 MATLAB 非调谐 P 参数提供；只在更新模型时配置端口尺寸。
    const mxArray* P=ssGetSFcnParam(S,0);
    if(!mxIsStruct(P) || mxGetNumberOfElements(P)!=1) {
        ssSetErrorStatus(S,"P must be MATLAB scalar struct");return;
    }
    const int N=mbGetInt(P,"N"),m=mbGetInt(P,"m"),n=mbGetInt(P,"n");
    if(N<1 || m<0 || n!=6+m) { ssSetErrorStatus(S,"Invalid P.N/m/n");return; }
    ssSetSFcnParamTunable(S,0,SS_PRM_NOT_TUNABLE);
    if(!ssSetNumInputPorts(S,2)) return;
    ssSetInputPortWidth(S,0,2*n);
    ssSetInputPortWidth(S,1,6*N);
    ssSetInputPortDirectFeedThrough(S,0,1);
    ssSetInputPortDirectFeedThrough(S,1,1);
    ssSetInputPortRequiredContiguous(S,0,1);
    ssSetInputPortRequiredContiguous(S,1,1);
    if(!ssSetNumOutputPorts(S,1)) return;
    ssSetOutputPortWidth(S,0,2*n);
    ssSetNumSampleTimes(S,1);
    ssSetNumPWork(S,1);
    // ssSetOptions(S,SS_OPTION_EXCEPTION_FREE_CODE);
}
static void mdlInitializeSampleTimes(SimStruct* S) {
    // S-Function 输出是连续状态导数的代数函数，连续采样时间由外部积分器驱动。
    ssSetSampleTime(S,0,CONTINUOUS_SAMPLE_TIME);
    ssSetOffsetTime(S,0,0.0);
}
#define MDL_START
static void mdlStart(SimStruct* S) {
    try {
        mb::Parameters P=mbmat::readParameters(ssGetSFcnParam(S,0));
        ssSetPWorkValue(S,0,new MBContext(std::move(P)));
    } catch(const std::exception& e) {
        // mexPrintf("multibody_sfun mdlStart: %s\n", e.what());
        ssSetErrorStatus(S,"multibody_sfun: invalid parameter P");
    }
}
static void mdlOutputs(SimStruct* S,int_T tid) {
    (void)tid;
    MBContext* c=static_cast<MBContext*>(ssGetPWorkValue(S,0));
    if(!c) {ssSetErrorStatus(S,"multibody_sfun: missing context");return;}
    const real_T* x=static_cast<const real_T*>(ssGetInputPortSignal(S,0));
    const real_T* force=static_cast<const real_T*>(ssGetInputPortSignal(S,1));
    real_T* dx=ssGetOutputPortRealSignal(S,0);
    try {
        // 输入采用 Eigen::Map 访问 Simulink 信号；core 接口当前会生成临时 Vec，
        // 后续性能优化可把 core 参数改为 Eigen::Ref<const Vec> 实现完全零拷贝。
        const Eigen::Map<const mb::Vec> xvec(x,2*c->P.n);
        const Eigen::Map<const mb::Vec> fvec(force,6*c->P.N);
        mb::Vec result;
        mb::rhs(xvec,fvec,c->P,c->W,result);
        Eigen::Map<mb::Vec>(dx,2*c->P.n)=result;
    } catch(const std::exception& e) {
        // mexPrintf("multibody_sfun mdlOutputs: %s\n",e.what());
        ssSetErrorStatus(S,"multibody_sfun: C++ RHS failed");
    }
}
static void mdlTerminate(SimStruct* S) {
    MBContext* c=static_cast<MBContext*>(ssGetPWorkValue(S,0));
    delete c;
    ssSetPWorkValue(S,0,nullptr);
}
#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
// 当前只支持 MATLAB 进程内 MEX 仿真；不声明支持独立代码生成。
#error "multibody_sfun is a MATLAB MEX S-Function; standalone codegen is not yet supported"
#endif
