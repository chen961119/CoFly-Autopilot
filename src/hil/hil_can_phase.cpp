#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_can_phase.h"
#include "hil/hil_runtime.h"
#include "config/aircraft_config.h"
#include "links/interaircraft_comm.h"
#include <cstring>

namespace {
using namespace Hil;
bool ready = false, quiet = true, quietSeen = false;
uint32_t quietSince = 0;
bool receiving = false, sending = false;
Job rxJob = Job::ReceiveState;
Evidence rx, tx;
LinkFault fault = LinkFault::None;

void fail(LinkFault reason) {
  if (fault == LinkFault::None) fault = reason;
}
bool pending() { return ready && !aircraftIsSingle() && CanFdDriver::pendingRx(); }
}

namespace Hil {
LinkFault linkFault() { return fault; }

void recordCanFrame(bool transmitting, unsigned slot, const CanFdDriver::Frame &frame, bool valid) {
  if (!valid) return fail(transmitting ? LinkFault::TxBusy : LinkFault::InvalidFrame);
  if (slot >= 6 || !(transmitting ? sending : receiving)) return fail(LinkFault::Unexpected);
  auto &e = transmitting ? tx : rx;
  auto &mask = transmitting ? e.txMask : e.rxMask;
  const auto bit = uint8_t(1u << slot);
  if (mask & bit) return fail(transmitting ? LinkFault::DuplicateTx : LinkFault::ExtraFrame);
  mask |= bit;
  e.bytes = frame.length;
  // ID 和载荷共同参与逐机校验。
  uint8_t bytes[2 + 32];
  if (frame.length != (frame.id < 0x180 ? 32 : AircraftSensorLink::STATE_BYTES)) return fail(LinkFault::InvalidFrame);
  put16(bytes, frame.id);
  std::memcpy(bytes + 2, frame.data, frame.length);
  e.hash[slot] = fingerprint(bytes, 2 + frame.length);
}

void encodeEvidence(uint8_t out[36], Action action, const Evidence &e) {
  std::memset(out, 0, 36);
  out[0] = uint8_t(action);
  out[1] = e.doneMask;
  out[2] = e.txMask;
  out[3] = e.rxMask;
  put16(out + 4, uint16_t(e.fault));
  put16(out + 6, e.bytes);
  for (unsigned i = 0; i < 6; ++i) put32(out + 8 + i * 4, e.hash[i]);
}
}

void hilBeginPhysicalCan() {
  resetInteraircraftLinks();
  ready = aircraftConfigurationValid() && beginInteraircraftLinks();
}

void hilStopCan() {
  quiet = true;
  quietSeen = receiving = sending = false;
}
void hilBeginQuiescence() { hilStopCan(); }

bool hilCanQuiescent(uint32_t stamp) {
  if (!ready || aircraftIsSingle()) return true;
  if (!CanFdDriver::idle()) {
    CanFdDriver::Frame discard;
    for (unsigned mb = 0; mb < CanFdDriver::rxCount; ++mb) CanFdDriver::take(mb, discard);
    quietSeen = false;
    return false;
  }
  if (!quietSeen) { quietSeen = true; quietSince = stamp; }
  return uint32_t(stamp - quietSince) >= 2;
}

void hilResetCan() {
  resetInteraircraftLinks();
  quiet = false;
  fault = ready ? LinkFault::None : LinkFault::Setup;
}

bool hilBeginCanStep() {
  if (pending()) fail(LinkFault::Unexpected);
  return fault == LinkFault::None;
}

void hilArmReceive(Hil::Action action) {
  rx = {};
  rxJob = action == Hil::Action::ArmUp ? Job::ReceiveState : Job::ReceiveCommand;
  receiving = true;
}

void hilServiceCan() {
  if (quiet || !pending()) return;
  if (!receiving) return fail(LinkFault::Unexpected);
  if (!Hil::dispatch(rxJob)) fail(LinkFault::InvalidFrame);
}

Hil::Evidence hilTransmitPhase(Hil::Action action) {
  tx = {};
  const bool state = action == Hil::Action::TxUp;
  sending = true;
  if (!Hil::dispatch(state ? Job::SendState : Job::SendCommand)) fail(LinkFault::TxBusy);
  sending = false;
  const uint8_t expected = state ? 1u << (aircraftId() - 2) : (1u << (aircraftCount() - 1)) - 1;
  // 手动模式在没有新遥控输入的拍次不重复下发。
  tx.doneMask = expected;
  if ((state || tx.txMask) && tx.txMask != expected) fail(LinkFault::Evidence);
  tx.fault = fault;
  return tx;
}

bool hilVerifyReceive(Hil::Action, uint8_t mask, const uint32_t hashes[6], bool &complete, Hil::Evidence &e) {
  if (!receiving || (rx.rxMask & ~mask)) fail(LinkFault::ExtraFrame);
  complete = rx.rxMask == mask;
  if (complete) {
    for (unsigned i = 0; i < 6; ++i)
      if (rx.hash[i] != hashes[i]) fail(LinkFault::Evidence);
    receiving = false;
    if (pending()) fail(LinkFault::ExtraFrame);
  }
  e = rx;
  e.fault = fault;
  return fault == LinkFault::None;
}
#endif
