// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：在原飞行 UART 编解码函数外增加 ARM/TX/RX 许可和逐帧证据，原线协议不变。mask bit0=左/B，bit1=右/C；核对帧长、字节预算、FNV 和完整帧数，发现杂字节/短写/坏帧立即失败。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N09 | HIL-only side table; original class layouts and packed payloads do not change.
#pragma once
#include "hil/hil_protocol.h"
namespace Hil {
enum class LinkKind:uint8_t {Command=0,Sensor=1};
enum class SerialFault:uint16_t {None=0,UnknownLink=1,TxCapacity=2,TxPartial=3,
  DuplicateTx=4,Checksum=5,Semantic=6,ExtraFrame=7,ByteBudget=8,Evidence=9,Unexpected=10};
struct LinkEvidence {
  const void *object=nullptr; LinkKind kind=LinkKind::Command; uint8_t side=0;
  bool txPermit=false,rxPermit=false,txDone=false,txSent=false;
  uint16_t rxFrames=0,rxReadBytes=0,txBytes=0,rxBytes=0;
  uint32_t txHash=0,rxHash=0,nextDue=0;
};
struct Evidence {
  uint8_t doneMask=0,txMask=0,rxMask=0;SerialFault fault=SerialFault::None;
  uint32_t txHash[2]{},rxHash[2]{};uint16_t txBytes[2]{},rxBytes[2]{},readBytes[2]{};
};
void serialClearAll(); bool serialRegister(LinkKind,const void*,uint8_t side);
void serialBeginStep(); void serialDisarm();
void serialArmRx(LinkKind,uint8_t mask); void serialArmTx(LinkKind,uint8_t mask);
bool serialTxAllowed(LinkKind,const void*);
void serialNotDue(LinkKind,const void*,uint32_t nextDue);
void serialSubmitted(LinkKind,const void*,const uint8_t*,size_t length,size_t submitted);
bool serialRxAllowed(LinkKind,const void*);
bool serialReadByte(LinkKind,const void*);
bool serialAcceptFrame(LinkKind,const void*,const uint8_t*,size_t);
void serialFault(SerialFault); SerialFault serialLastFault();
Evidence serialEvidence(LinkKind);
bool serialVerify(LinkKind,uint8_t expectedMask,const uint32_t hashes[2],bool &complete);
void encodeEvidence(uint8_t out[36],Action,const Evidence&);
}
