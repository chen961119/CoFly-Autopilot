#pragma once
#if !defined(COFLY_BUILD_SIL) || !COFLY_BUILD_HIL
#error "The desktop port must never be included in a board build"
#endif
#include <cmath>
#include <cstdint>
#include <cstring>
#include "hil/hil_clock.h"
using std::abs;
using std::isfinite;
#define PI 3.14159265358979323846
template<class T,class L,class H>
inline auto constrain(T x,L lo,H hi){return x<lo?lo:(x>hi?hi:x);}
inline uint32_t micros(){return Hil::communicationUs();}
inline uint32_t millis(){return Hil::communicationMs();}

struct Print {
    virtual size_t write(uint8_t)=0;
    void print(const char*){}
    void println(const char*){}
    void printf(const char*,...){}
};
