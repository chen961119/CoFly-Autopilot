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

// Only the byte transport is simulated. The firmware owns framing and cadence.
struct Stream {
    Stream *peer=nullptr;
    uint8_t data[256]{};
    unsigned head=0, tail=0;
    void begin(unsigned long){}
    void addMemoryForWrite(uint8_t*,size_t){}
    int availableForWrite() const {return sizeof(data);}
    int available() const {return int(tail-head);}
    int read(){return available()?data[head++%sizeof(data)]:-1;}
    size_t write(const uint8_t *src,size_t len){
        if(!peer || len>sizeof(data)-peer->available())return 0;
        for(size_t i=0;i<len;i++)peer->data[peer->tail++%sizeof(data)]=src[i];
        return len;
    }
};
inline Stream Serial3,Serial5;
// A synchronous memory transfer has no pending transmit bytes.
constexpr unsigned LPUART_STAT_TC=1;
struct SilUart { unsigned STAT=LPUART_STAT_TC; };
inline SilUart IMXRT_LPUART2,IMXRT_LPUART8;

struct Print {
    virtual size_t write(uint8_t)=0;
    void print(const char*){}
    void println(const char*){}
    void printf(const char*,...){}
};
