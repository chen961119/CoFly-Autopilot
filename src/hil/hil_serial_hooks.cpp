// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：在原飞行 UART 编解码函数外增加 ARM/TX/RX 许可和逐帧证据，原线协议不变。mask bit0=左/B，bit1=右/C；核对帧长、字节预算、FNV 和完整帧数，发现杂字节/短写/坏帧立即失败。
// CoFly HIL NEW | 2026-10-21 v1.0
// New platform-independent HIL evidence implementation, also executed in native host tests.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_serial_hooks.h"
namespace Hil {
namespace {LinkEvidence links[4];unsigned count=0;SerialFault fault=SerialFault::None;
LinkEvidence*find(LinkKind k,const void*p){for(unsigned i=0;i<count;++i)if(links[i].kind==k&&links[i].object==p)return &links[i];serialFault(SerialFault::UnknownLink);return nullptr;}}
void serialFault(SerialFault f){if(fault==SerialFault::None)fault=f;}
SerialFault serialLastFault(){return fault;}
void serialClearAll(){count=0;fault=SerialFault::None;for(auto&l:links)l=LinkEvidence{};}
bool serialRegister(LinkKind k,const void*p,uint8_t side){
  if(!p||(side!=1&&side!=2)||count==4){serialFault(SerialFault::UnknownLink);return false;}
  for(unsigned i=0;i<count;++i)if(links[i].kind==k&&links[i].side==side){serialFault(SerialFault::UnknownLink);return false;}
  auto&l=links[count++];l.object=p;l.kind=k;l.side=side;return true;
}
void serialBeginStep(){fault=SerialFault::None;for(unsigned i=0;i<count;++i){auto old=links[i];links[i]=LinkEvidence{};
  links[i].object=old.object;links[i].kind=old.kind;links[i].side=old.side;}}
void serialDisarm(){for(unsigned i=0;i<count;++i)links[i].txPermit=links[i].rxPermit=false;}
void serialArmRx(LinkKind k,uint8_t mask){for(unsigned i=0;i<count;++i)if(links[i].kind==k)links[i].rxPermit=(mask&links[i].side)!=0;}
void serialArmTx(LinkKind k,uint8_t mask){for(unsigned i=0;i<count;++i)if(links[i].kind==k)links[i].txPermit=(mask&links[i].side)!=0;}
bool serialTxAllowed(LinkKind k,const void*p){auto*l=find(k,p);return l&&fault==SerialFault::None&&l->txPermit&&!l->txDone;}
void serialNotDue(LinkKind k,const void*p,uint32_t next){auto*l=find(k,p);if(!l)return;l->txDone=true;l->txPermit=false;l->nextDue=next;}
void serialSubmitted(LinkKind k,const void*p,const uint8_t*b,size_t n,size_t submitted){auto*l=find(k,p);if(!l)return;
  if(l->txDone){serialFault(SerialFault::DuplicateTx);return;}l->txDone=true;l->txPermit=false;
  if(n!=submitted){serialFault(SerialFault::TxPartial);return;}l->txSent=true;l->txBytes=uint16_t(n);l->txHash=fingerprint(b,n);}
bool serialRxAllowed(LinkKind k,const void*p){auto*l=find(k,p);return l&&fault==SerialFault::None&&l->rxPermit;}
bool serialReadByte(LinkKind k,const void*p){auto*l=find(k,p);if(!l)return false;
  if(++l->rxReadBytes>128){serialFault(SerialFault::ByteBudget);return false;}return true;}
bool serialAcceptFrame(LinkKind k,const void*p,const uint8_t*b,size_t n){auto*l=find(k,p);if(!l)return false;
  if(!l->rxPermit||l->rxFrames){serialFault(SerialFault::ExtraFrame);return false;}
  if((k==LinkKind::Command&&(n!=40||b[2]>1))||
     (k==LinkKind::Sensor&&(n!=34||b[2]>1||(b[2]!=0)!=(l->side==1)))){serialFault(SerialFault::Semantic);return false;}
  l->rxFrames=1;l->rxBytes=uint16_t(n);l->rxHash=fingerprint(b,n);return true;}
Evidence serialEvidence(LinkKind k){Evidence e;e.fault=fault;for(unsigned i=0;i<count;++i){const auto&l=links[i];if(l.kind!=k)continue;
  unsigned s=l.side==1?0:1;if(l.txDone)e.doneMask|=l.side;if(l.txSent)e.txMask|=l.side;if(l.rxFrames)e.rxMask|=l.side;
  e.txHash[s]=l.txHash;e.rxHash[s]=l.rxHash;e.txBytes[s]=l.txBytes;e.rxBytes[s]=l.rxBytes;e.readBytes[s]=l.rxReadBytes;}return e;}
bool serialVerify(LinkKind k,uint8_t expected,const uint32_t hashes[2],bool&complete){complete=false;if(fault!=SerialFault::None)return false;
  uint8_t armed=0;for(unsigned i=0;i<count;++i)if(links[i].kind==k&&links[i].rxPermit)armed|=links[i].side;
  if(!armed||(expected&~armed)){serialFault(SerialFault::Evidence);return false;}
  for(unsigned i=0;i<count;++i){auto&l=links[i];if(l.kind!=k||!l.rxPermit)continue;bool wanted=(expected&l.side)!=0;
    if(!wanted){if(l.rxFrames||l.rxReadBytes){serialFault(SerialFault::Evidence);return false;}}
    else {if(!l.rxFrames)return true;unsigned s=l.side==1?0:1;
      if(l.rxReadBytes!=l.rxBytes||l.rxHash!=hashes[s]){serialFault(SerialFault::Evidence);return false;}}}
  complete=true;for(unsigned i=0;i<count;++i)if(links[i].kind==k)links[i].rxPermit=false;return true;}
void encodeEvidence(uint8_t out[36],Action action,const Evidence&e){
  for(unsigned i=0;i<36;++i)out[i]=0;out[0]=uint8_t(action);out[1]=e.doneMask;out[2]=e.txMask;out[3]=e.rxMask;
  put16(out+4,uint16_t(e.fault));for(unsigned s=0;s<2;++s){put32(out+8+4*s,e.txHash[s]);put32(out+16+4*s,e.rxHash[s]);
    put16(out+24+2*s,e.txBytes[s]);put16(out+28+2*s,e.rxBytes[s]);put16(out+32+2*s,e.readBytes[s]);}
}
}
#endif
