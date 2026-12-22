#define S_FUNCTION_NAME surface_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "surface_mapping.h"

static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S, 2);
    if (ssGetSFcnParamsCount(S) != 2) return;
    const mxArray *count = ssGetSFcnParam(S,0), *travel = ssGetSFcnParam(S,1);
    if (!mxIsDouble(count) || mxIsComplex(count) || mxGetNumberOfElements(count)!=1 ||
        !(mxGetScalar(count)>=1. && mxGetScalar(count)<=7. && floor(mxGetScalar(count))==mxGetScalar(count))) {
        ssSetErrorStatus(S,"Invalid aircraft count."); return;
    }
    if (!mxIsDouble(travel) || mxIsComplex(travel) || mxIsSparse(travel) || mxGetNumberOfElements(travel)!=4) {
        ssSetErrorStatus(S,"Expected [aileron up, aileron down, elevator up, elevator down] in degrees."); return;
    }
    for (int i=0; i<4; ++i) {
        const double value = mxGetDoubles(travel)[i];
        if (!(value > 0. && value <= 90.)) {
            ssSetErrorStatus(S,"Expected positive angular travels up to 90 degrees."); return;
        }
    }
    ssSetSFcnParamTunable(S,0,SS_PRM_NOT_TUNABLE);
    ssSetSFcnParamTunable(S,1,SS_PRM_NOT_TUNABLE);
    const int width = 4*(int)mxGetScalar(count);
    if (!ssSetNumInputPorts(S,1) || !ssSetNumOutputPorts(S,1)) return;
    ssSetInputPortWidth(S,0,width);
    ssSetInputPortDirectFeedThrough(S,0,1);
    ssSetInputPortRequiredContiguous(S,0,1);
    ssSetOutputPortWidth(S,0,width);
    ssSetNumSampleTimes(S,1);
}
static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S,0,INHERITED_SAMPLE_TIME);
    ssSetOffsetTime(S,0,0.);
}
static void mdlOutputs(SimStruct *S,int_T tid) {
    (void)tid;
    cofly_surface_angles(ssGetInputPortRealSignal(S,0),ssGetInputPortWidth(S,0)/4,
                         mxGetDoubles(ssGetSFcnParam(S,1)),ssGetOutputPortRealSignal(S,0));
}
static void mdlTerminate(SimStruct *S) { (void)S; }
#include "simulink.c"
