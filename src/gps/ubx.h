#pragma once

#include "gps/gps.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
namespace Gps::Ubx {
// u-blox 8/M8 Receiver Description UBX-13003221，UART1，协议版本 15～23。
enum class Message { None, Port, PVT, Ack, Nak, Nmea };
enum class Command : uint8_t { Port = 0x00, Rate = 0x08, Navigation = 0x24, PVT = 0x01 };
struct Packet {
  uint8_t data[44]{}; // 最大为 CFG-NAV5
  unsigned size;
};
Packet pollPort();
Packet configure(Command command, uint32_t baud);

class Parser {
public:
  Message push(uint8_t byte);
  Fix fix() const;
  Command acknowledged() const { return Command(buffer[7]); }
  void reset();
  uint32_t checksumErrors = 0;

private:
  // 仅缓存本驱动使用的消息。丢字节后在已有数据中重新寻找同步字。
  uint8_t buffer[100]{};
  unsigned used = 0;
  void resync();
  bool nmeaByte(uint8_t byte);
  unsigned nmeaLength = 0;
  uint8_t parity = 0, hexDigits = 0;
};
} // namespace Gps::Ubx
#endif
