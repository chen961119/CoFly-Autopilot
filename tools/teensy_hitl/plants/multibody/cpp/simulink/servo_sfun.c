#define S_FUNCTION_NAME servo_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include <string.h>
#include "../../../servo_dynamics.h"

/* Multibody holds the actual angles constant throughout all RK stages.
   Throttle goes straight to the propulsion model. */
static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S,1);
    if (ssGetSFcnParamsCount(S)!=1) return;
    const mxArray *count=ssGetSFcnParam(S,0);
    if (!mxIsDouble(count) || mxIsComplex(count) || mxGetNumberOfElements(count)!=1 ||
        !(mxGetScalar(count)>=1 && mxGetScalar(count)<=7 && floor(mxGetScalar(count))==mxGetScalar(count))) {
        ssSetErrorStatus(S,"Invalid servo aircraft count."); return;
    }
    const int n=(int)mxGetScalar(count);
    ssSetSFcnParamTunable(S,0,SS_PRM_NOT_TUNABLE);
    ssSetNumDiscStates(S,3*n);
    if (!ssSetNumInputPorts(S,1) || !ssSetNumOutputPorts(S,1)) return;
    ssSetInputPortWidth(S,0,4*n);
    ssSetInputPortDirectFeedThrough(S,0,1);
    ssSetInputPortRequiredContiguous(S,0,1);
    ssSetOutputPortWidth(S,0,4*n);
    ssSetNumSampleTimes(S,1);
}
static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S,0,COFLY_SERVO_STEP_MS * .001);
    ssSetOffsetTime(S,0,0.);
}
#define MDL_INITIALIZE_CONDITIONS
static void mdlInitializeConditions(SimStruct *S) {
    memset(ssGetRealDiscStates(S),0,sizeof(real_T)*ssGetNumDiscStates(S));
}
static void mdlOutputs(SimStruct *S,int_T tid) {
    (void)tid;
    const int n=ssGetInputPortWidth(S,0)/4;
    real_T *out=ssGetOutputPortRealSignal(S,0);
    memcpy(out,ssGetRealDiscStates(S),3*n*sizeof(*out));
    memcpy(out+3*n,ssGetInputPortRealSignal(S,0)+3*n,n*sizeof(*out));
}
#define MDL_UPDATE
static void mdlUpdate(SimStruct *S,int_T tid) {
    (void)tid;
    cofly_servo_step(ssGetRealDiscStates(S),ssGetInputPortRealSignal(S,0),
                     3*(ssGetInputPortWidth(S,0)/4));
}
static void mdlTerminate(SimStruct *S) { (void)S; }
#include "simulink.c"
