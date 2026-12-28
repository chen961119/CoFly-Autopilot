#pragma once
#include <stdint.h>
#include "config/hil_config.h"

namespace CanFdDriver {
// MB0 接收主机命令，MB1..6 各接收一架从机状态。ID 0 表示该邮箱不用。
constexpr unsigned rxCount = 7;
// MB7..12 在 A 上分别下发 B..G 的命令，从机仅用 MB7 上报自身状态。
constexpr unsigned txCount = 6;
struct Frame {
  uint16_t id;
  uint8_t length;
  uint8_t data[64];
};
// MB13 独立于状态和指令。主机读发送完成时标，从机读接收时标。
constexpr uint16_t syncId = 0x200;
#pragma pack(push, 1)
struct SyncMessage {
  uint8_t version, kind;
  uint32_t sequence;
  uint8_t padding[2];
};
#pragma pack(pop)
static_assert(sizeof(SyncMessage) == 8);
struct SyncEvent {
  SyncMessage message;
  uint32_t referenceUs;
  uint16_t referenceTick, frameTick;
};
bool begin(const uint16_t (&ids)[rxCount], bool master);
#if COFLY_BUILD_HIL
bool pendingRx();
bool idle();
#else
bool syncPending();
bool beginRead(SyncEvent &sync);
bool submitSync(const SyncMessage &message);
#endif
bool take(unsigned mailbox, Frame &frame);
void resume();
bool submit(unsigned channel, const Frame &frame);
}
