/* One start per rising edge. A held switch never repeats a sequence. */
#define S_FUNCTION_NAME cofly_sequence_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include <math.h>

static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S,2);
    if (ssGetSFcnParamsCount(S)!=2) return;
    ssSetSFcnParamTunable(S,0,SS_PRM_NOT_TUNABLE);
    ssSetSFcnParamTunable(S,1,SS_PRM_NOT_TUNABLE);
    if (!ssSetNumInputPorts(S,1) || !ssSetNumOutputPorts(S,1)) return;
    ssSetInputPortWidth(S,0,1);
    ssSetInputPortDirectFeedThrough(S,0,1);
    ssSetInputPortRequiredContiguous(S,0,1);
    ssSetOutputPortWidth(S,0,8);
    ssSetNumDiscStates(S,2);
    ssSetNumSampleTimes(S,1);
}
static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S,0,0.002);
    ssSetOffsetTime(S,0,0);
}
#define MDL_INITIALIZE_CONDITIONS
static void mdlInitializeConditions(SimStruct *S) {
    const mxArray *table=ssGetSFcnParam(S,0);
    if (!mxIsDouble(table) || mxIsSparse(table) || mxIsComplex(table) ||
        mxGetM(table)<1 || mxGetN(table)!=9 || !mxIsDouble(ssGetSFcnParam(S,1)) ||
        mxGetNumberOfElements(ssGetSFcnParam(S,1))!=1) {
        ssSetErrorStatus(S,"Invalid radio sequence or trigger time."); return;
    }
    real_T *x=ssGetRealDiscStates(S);
    x[0]=0; x[1]=0;
}
static int enabled(SimStruct *S) {
    double start=mxGetScalar(ssGetSFcnParam(S,1));
    return start<0 ? *ssGetInputPortRealSignal(S,0)>0.5 : ssGetT(S)+1e-9>=start;
}
static void mdlOutputs(SimStruct *S,int_T tid) {
    (void)tid;
    const mxArray *table=ssGetSFcnParam(S,0);
    const double *v=mxGetPr(table);
    const size_t n=mxGetM(table);
    const real_T *x=ssGetRealDiscStates(S);
    size_t row=0;
    if (enabled(S) && n>1) {
        double elapsed=x[0] ? ssGetT(S)-x[1] : 0;
        while (row+1<n && v[row+1]-v[1]<=elapsed+1e-9) ++row;
    }
    real_T *out=ssGetOutputPortRealSignal(S,0);
    for (int j=0;j<8;j++) out[j]=v[(j+1)*n+row];
}
#define MDL_UPDATE
static void mdlUpdate(SimStruct *S,int_T tid) {
    (void)tid;
    real_T *x=ssGetRealDiscStates(S);
    int on=enabled(S);
    if (on && !x[0]) x[1]=ssGetT(S);
    x[0]=on;
}
static void mdlTerminate(SimStruct *S) { (void)S; }
#include "simulink.c"
