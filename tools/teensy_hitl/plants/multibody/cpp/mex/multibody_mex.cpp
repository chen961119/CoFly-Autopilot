// MATLAB 命令接口（一个二进制同时包含初始化、RHS 和中间矩阵调试）。
// Matlab 用法：h=multibody_mex('init',P);
//           dx=multibody_mex('rhs',h,x,Finput);
//           T=multibody_mex('eval_terms',h,x,Finput);
//           multibody_mex('free',h);
#include "multibody_core.hpp"
#include "matlab_parameters.hpp"
#include "mex.h"
#include <map>
#include <memory>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
struct Context {
    mb::Parameters P;
    mb::Workspace W;
    explicit Context(mb::Parameters p):P(std::move(p)),W(P){}
};
std::map<std::uint64_t,std::unique_ptr<Context>> objects;
std::uint64_t nextId=1;
bool registered=false;
void cleanup() { objects.clear(); }
std::string command(const mxArray* x) {
    if(!mxIsChar(x)) throw std::invalid_argument("First argument must be char command");
    char b[80]={0};
    if(mxGetString(x,b,sizeof(b))!=0) throw std::invalid_argument("Invalid command string");
    return std::string(b);
}
std::uint64_t handleId(const mxArray* x) {
    if(mxGetClassID(x)!=mxUINT64_CLASS || mxGetNumberOfElements(x)!=1)
        throw std::invalid_argument("handle must be scalar uint64 from init");
    return *static_cast<const std::uint64_t*>(mxGetData(x));
}
Context& findContext(const mxArray* x) {
    auto it=objects.find(handleId(x));
    if(it==objects.end()) throw std::invalid_argument("Unknown or freed MEX context handle");
    return *it->second;
}
}
void mexFunction(int nlhs,mxArray* plhs[],int nrhs,const mxArray* prhs[]) {
    try {
        if(nrhs<1) throw std::invalid_argument("Usage: multibody_mex(command,...)");
        const auto cmd=command(prhs[0]);
        if(cmd=="init") {
            if(nrhs!=2 || nlhs!=1) throw std::invalid_argument("h=multibody_mex('init',P)");
            auto p=mbmat::readParameters(prhs[1]);
            auto h=nextId++;
            objects.emplace(h,std::unique_ptr<Context>(new Context(std::move(p))));
            if(!registered) {mexAtExit(cleanup);registered=true;}
            mexLock();  // 有活动句柄时避免意外 clear MEX
            plhs[0]=mxCreateNumericMatrix(1,1,mxUINT64_CLASS,mxREAL);
            *static_cast<std::uint64_t*>(mxGetData(plhs[0]))=h;
            return;
        }
        if(cmd=="free") {
            if(nrhs!=2 || nlhs!=0) throw std::invalid_argument("multibody_mex('free',h)");
            auto h=handleId(prhs[1]);
            auto it=objects.find(h);
            if(it==objects.end()) throw std::invalid_argument("Cannot free unknown handle");
            objects.erase(it);
            mexUnlock();
            return;
        }
        if(cmd=="rhs" || cmd=="eval_terms") {
            if(nrhs!=4 || nlhs!=1) throw std::invalid_argument("y=multibody_mex('rhs'/'eval_terms',h,x,Finput)");
            Context& c=findContext(prhs[1]);
            mb::Vec x=mbmat::readVector(prhs[2],2*c.P.n,"x");
            mb::Vec F=mbmat::readVector(prhs[3],6*c.P.N,"Finput");
            if(cmd=="rhs") {
                mb::Vec dx;
                mb::rhs(x,F,c.P,c.W,dx);
                plhs[0]=mbmat::toMx(dx);
            } else {
                mb::compute_terms(x,F,c.P,c.W);
                plhs[0]=mbmat::makeTerms(c.W.terms,c.P);
            }
            return;
        }
        if(cmd=="info") {
            if(nrhs!=2 || nlhs!=1) throw std::invalid_argument("info=multibody_mex('info',h)");
            const Context& c=findContext(prhs[1]);
            const char* fields[]={"N","m","n","state_length","force_length"};
            plhs[0]=mxCreateStructMatrix(1,1,5,fields);
            mxSetField(plhs[0],0,"N",mxCreateDoubleScalar(c.P.N));
            mxSetField(plhs[0],0,"m",mxCreateDoubleScalar(c.P.m));
            mxSetField(plhs[0],0,"n",mxCreateDoubleScalar(c.P.n));
            mxSetField(plhs[0],0,"state_length",mxCreateDoubleScalar(2*c.P.n));
            mxSetField(plhs[0],0,"force_length",mxCreateDoubleScalar(6*c.P.N));
            return;
        }
        throw std::invalid_argument("Unknown command: "+cmd);
    } catch(const std::exception& e) {
        mexErrMsgIdAndTxt("multibody:cpp", "%s",e.what());
    } catch(...) {
        mexErrMsgIdAndTxt("multibody:cpp", "Unknown C++ exception");
    }
}
