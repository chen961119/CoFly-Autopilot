// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 处理字节序、CRC16、FNV 和报文边界。State 线上姿态 deg、机体系 p/q/r deg/s、空速 m/s。拒绝 NaN/Inf 和非法 flags。握手检查 Schema。
// CoFly HIL NEW | 2026-10-21 v1.0
// New module. Small-endian and CCITT-FALSE helpers ported from donor hil_mode.cpp L32-50.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_protocol.h"
#include <string.h>
namespace Hil {
uint16_t u16(const uint8_t*p){return uint16_t(p[0])|uint16_t(p[1])<<8;}
uint32_t u32(const uint8_t*p){return uint32_t(p[0])|uint32_t(p[1])<<8|uint32_t(p[2])<<16|uint32_t(p[3])<<24;}
void put16(uint8_t*p,uint16_t n){p[0]=uint8_t(n);p[1]=uint8_t(n>>8);}
void put32(uint8_t*p,uint32_t n){for(uint8_t i=0;i<4;++i)p[i]=uint8_t(n>>(8*i));}
float f32(const uint8_t*p){uint32_t bits=u32(p);float f;memcpy(&f,&bits,4);return f;}
void putFloat(uint8_t*p,float f){uint32_t bits;memcpy(&bits,&f,4);put32(p,bits);}
uint16_t crc16(const uint8_t*p,size_t n){uint16_t crc=0xffff;while(n--){crc^=uint16_t(*p++)<<8;
  for(uint8_t i=0;i<8;++i)crc=crc&0x8000?uint16_t((crc<<1)^0x1021):uint16_t(crc<<1);}return crc;}
uint32_t fingerprint(const uint8_t*p,size_t n){uint32_t v=2166136261u;while(n--)v=(v^*p++)*16777619u;return v;}
bool finite(float f){uint32_t bits;memcpy(&bits,&f,4);
  // A volatile integer observation preserves classification under -ffast-math.
  volatile uint32_t exponent=bits&0x7f800000u;return exponent!=0x7f800000u;}
bool decode(const Frame&f,Decoded&d){
  if(f.length<HeaderBytes+2||f.length>MaxFrame)return false;
  const uint8_t*p=f.bytes;const uint16_t n=u16(p+7);
  if(p[0]!=0xa5||p[1]!=0x5a||p[2]!=ProtocolVersion||p[4]!=0||n>MaxPayload||
     f.length!=HeaderBytes+n+2||crc16(p+2,HeaderBytes-2+n)!=u16(p+HeaderBytes+n))return false;
  if(p[3]<uint8_t(Message::Hello)||p[3]>uint8_t(Message::Tuned))return false;
  d.type=Message(p[3]);d.source=p[5];d.destination=p[6];d.length=n;
  d.session=u32(p+9);d.step=u32(p+13);d.payload=p+HeaderBytes;return true;
}
bool encode(Frame&f,Message t,uint8_t src,uint8_t dst,uint32_t session,uint32_t step,const uint8_t*p,uint16_t n){
  if(n>MaxPayload||(n&&!p))return false;
  uint8_t*b=f.bytes;b[0]=0xa5;b[1]=0x5a;b[2]=ProtocolVersion;b[3]=uint8_t(t);b[4]=0;b[5]=src;b[6]=dst;
  put16(b+7,n);put32(b+9,session);put32(b+13,step);if(n)memcpy(b+HeaderBytes,p,n);
  put16(b+HeaderBytes+n,crc16(b+2,HeaderBytes-2+n));f.length=uint16_t(HeaderBytes+n+2);return true;
}
bool decodeState(const uint8_t*p,uint16_t n,State&s){
  if(n!=64)return false;
  State candidate;float values[15];
  for(unsigned i=0;i<15;++i){
    // Reject wire NaN/Inf BEFORE constructing floats; do not rely on FP comparisons.
    if((u32(p+4*i)&0x7f800000u)==0x7f800000u)return false;
    values[i]=f32(p+4*i);
  }
  candidate.flags=u32(p+60);if(candidate.flags&~(StateOutputPermit|StateRadioFrame))return false;
  // Numerical admissibility limits, not flight-envelope or calibration claims.
  for(unsigned i=0;i<3;++i){if(values[i]<-3600||values[i]>3600||values[i+3]<-10000||values[i+3]>10000)return false;
    candidate.attitudeDeg[i]=values[i];candidate.rateDeg[i]=values[i+3];}
  if(values[6]<0||values[6]>1000)return false;candidate.airspeed=values[6];
  for(unsigned i=0;i<8;++i){
    const float us=values[i+7];
    if(candidate.flags&StateRadioFrame){
      if(us<800 || us>2200 || us!=int(us))return false;
    }
    candidate.radio[i]=us;
  }
  s=candidate;return true;
}
}
#endif
