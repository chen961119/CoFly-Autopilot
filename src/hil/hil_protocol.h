// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 处理字节序、CRC16、FNV 和报文边界。State 线上姿态 deg、机体系 p/q/r deg/s、空速 m/s。拒绝 NaN/Inf 和非法 flags。握手检查 Schema。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N15 | 2026-10-21 v1.0 | Frozen three-board UDP wire contract (protocol version 2).
#pragma once
#include <stdint.h>
#include <stddef.h>
namespace Hil {
constexpr uint8_t ProtocolVersion=2;
constexpr size_t HeaderBytes=17, MaxPayload=128, MaxFrame=HeaderBytes+MaxPayload+2;
constexpr uint32_t NoStep=0xffffffffu;
enum class Message:uint8_t { Hello=1, HelloAck=2, Prepare=3, Prepared=4,
  Phase=5, PhaseAck=6, Run=7, Result=8, Error=9, Abort=10, Aborted=11,
  Quiesce=12, Quiesced=13, Commit=14, Committed=15, ParamChunk=16, ParamAck=17, Tune=18, Tuned=19 };
constexpr uint32_t VirtualSupported=64, VirtualActive=128, VirtualTuning=1u<<24;
// Optional COMMIT payload: poll node, acknowledged node, result, failed-save mask.
// Only negotiated on physical boards. A polled node can return one TUNE record.
constexpr uint32_t UsbTuning=1u<<26;
constexpr size_t ParamChunkBytes=124, MaxParamBytes=16384;
enum class Action:uint8_t { ArmUp=1, TxUp=2, VerifyUp=3, ArmDown=4, TxDown=5, VerifyDown=6 };
enum class Error:uint16_t { None=0, Header=1, Contract=2, Session=3, Order=4,
  Conflict=5, Input=6, Serial=7, Control=8, Timeout=9, Busy=10, CacheFull=11, Profile=12 };
struct Frame { uint8_t bytes[MaxFrame]{}; uint16_t length=0; };
struct Decoded { Message type{}; uint8_t source=0,destination=0;
  uint32_t session=0,step=0; const uint8_t *payload=nullptr; uint16_t length=0; };
struct State { float attitudeDeg[3]{}, rateDeg[3]{}, airspeed=0, radio[8]{}; uint32_t flags=0; };
constexpr uint32_t StateOutputPermit=1;
constexpr uint32_t StateRadioFrame=2; // A 收到一帧八通道接收机等效脉宽
uint16_t u16(const uint8_t*); uint32_t u32(const uint8_t*);
void put16(uint8_t*,uint16_t); void put32(uint8_t*,uint32_t);
float f32(const uint8_t*); void putFloat(uint8_t*,float);
uint16_t crc16(const uint8_t*,size_t);
uint32_t fingerprint(const uint8_t*,size_t);
bool finite(float);
bool decode(const Frame&,Decoded&);
bool encode(Frame&,Message,uint8_t source,uint8_t destination,uint32_t session,uint32_t step,
            const uint8_t *payload,uint16_t length);
bool decodeState(const uint8_t*,uint16_t,State&);
}
