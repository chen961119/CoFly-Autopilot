#pragma once
#include "hil/hil_protocol.h"
#include "links/can_fd_driver.h"

namespace Hil {
enum class LinkFault : uint16_t {
  None, Setup, TxBusy, DuplicateTx, InvalidFrame, ExtraFrame, Evidence, Unexpected
};
// 每个 bit 代表 B..G 中的一架。收发阶段分开核对，单次回复最多六个摘要。
struct Evidence {
  uint8_t doneMask = 0, txMask = 0, rxMask = 0;
  LinkFault fault = LinkFault::None;
  uint32_t hash[6]{};
  uint16_t bytes = 0;
};
LinkFault linkFault();
void recordCanFrame(bool sending, unsigned slot, const CanFdDriver::Frame &frame, bool valid);
void encodeEvidence(uint8_t out[36], Action action, const Evidence &e);
}

void hilBeginPhysicalCan();
void hilBeginQuiescence();
bool hilCanQuiescent(uint32_t stamp);
void hilResetCan();
bool hilBeginCanStep();
void hilServiceCan();
void hilArmReceive(Hil::Action);
Hil::Evidence hilTransmitPhase(Hil::Action);
bool hilVerifyReceive(Hil::Action, uint8_t mask, const uint32_t hashes[6], bool &complete, Hil::Evidence &);
void hilStopCan();
