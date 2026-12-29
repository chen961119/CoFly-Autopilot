#include "gps/ubx.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
#include "math/units.h"
#include <cstring>

namespace Gps::Ubx {
namespace {
constexpr uint8_t sync1 = 0xb5, sync2 = 0x62;
uint16_t u16(const uint8_t *p) { return uint16_t(p[0]) | uint16_t(p[1]) << 8; }
uint32_t u32(const uint8_t *p) { return u16(p) | uint32_t(u16(p + 2)) << 16; }
int32_t i32(const uint8_t *p) { return static_cast<int32_t>(u32(p)); }

uint16_t checksum(const uint8_t *bytes, unsigned size) {
  uint8_t a = 0, b = 0;
  while (size--) {
    a += *bytes++;
    b += a;
  }
  return uint16_t(a) | uint16_t(b) << 8;
}

Packet frame(Packet packet, Command command, unsigned length) {
  auto *p = packet.data;
  p[0] = sync1;
  p[1] = sync2;
  p[2] = 0x06;
  p[3] = uint8_t(command);
  p[4] = uint8_t(length);
  const uint16_t check = checksum(p + 2, length + 4);
  p[6 + length] = uint8_t(check);
  p[7 + length] = uint8_t(check >> 8);
  packet.size = length + 8;
  return packet;
}

Message identify(const uint8_t *header) {
  const unsigned length = u16(header + 4);
  if (header[2] == 0x01 && header[3] == 0x07 && (length == 92 || length == 84))
    return Message::PVT;
  if (header[2] == 0x06 && header[3] == 0x00 && length == 20) return Message::Port;
  if (header[2] == 0x05 && length == 2) {
    if (header[3] == 1) return Message::Ack;
    if (header[3] == 0) return Message::Nak;
  }
  return Message::None;
}
} // namespace

Packet pollPort() {
  // 空负载只查询当前串口。收到 UBX 应答或带校验的 NMEA 后才下发配置。
  return frame({}, Command::Port, 0);
}

Packet configure(Command command, uint32_t baud) {
  Packet packet{};
  auto *p = packet.data + 6;
  switch (command) {
    case Command::Port:
      p[0] = 1; // UART1，8N1，保持模块原波特率
      p[4] = 0xd0;
      p[5] = 0x08;
      for (unsigned i = 0; i < 4; ++i) p[8 + i] = uint8_t(baud >> (8 * i));
      p[12] = 3; // 输入 UBX + NMEA
      p[14] = 1; // 输出 UBX
      return frame(packet, command, 20);
    case Command::Rate:
      p[0] = 200; // 200 ms，每次测量做一次导航解算，GPS 时间
      p[2] = 1;
      p[4] = 1;
      return frame(packet, command, 6);
    case Command::Navigation:
      p[0] = 0x05; // 只设置动态模型和定位模式
      p[2] = 7;    // Airborne <2g
      p[3] = 2;    // 3D only
      return frame(packet, command, 36);
    case Command::PVT:
      p[0] = 0x01;
      p[1] = 0x07;
      p[2] = 1; // 当前端口每个历元输出一次 NAV-PVT
      return frame(packet, command, 3);
  }
  return {};
}

void Parser::reset() {
  used = nmeaLength = 0;
  hexDigits = 0;
}

// 仅用于识别上电时只输出 NMEA 的接收机。定位数据统一取同一条 UBX-NAV-PVT。
bool Parser::nmeaByte(uint8_t byte) {
  if (byte == '$') {
    nmeaLength = 1;
    parity = hexDigits = 0;
    return false;
  }
  if (!nmeaLength) return false;
  if (hexDigits) {
    const uint8_t nibble = hexDigits == 2 ? parity >> 4 : parity & 15;
    const bool match = byte == (nibble < 10 ? '0' + nibble : 'A' + nibble - 10);
    if (!match || --hexDigits == 0) nmeaLength = 0;
    return match && !hexDigits;
  }
  if ((nmeaLength == 1 && byte != 'G') || byte < 32 || byte > 126 || nmeaLength > 128)
    nmeaLength = 0;
  else if (byte == '*' && nmeaLength > 6) hexDigits = 2;
  else {
    parity ^= byte;
    ++nmeaLength;
  }
  return false;
}

void Parser::resync() {
  unsigned start = 1;
  while (start < used && buffer[start] != sync1) ++start;
  used -= start;
  if (used) std::memmove(buffer, buffer + start, used);
}

Message Parser::push(uint8_t byte) {
  if (!used && byte != sync1) return nmeaByte(byte) ? Message::Nmea : Message::None;
  nmeaLength = 0;
  buffer[used++] = byte;
  while (used >= 2) {
    if (buffer[1] != sync2) { resync(); continue; }
    if (used < 6) break;
    const Message kind = identify(buffer);
    if (kind == Message::None) { resync(); continue; }
    const unsigned n = u16(buffer + 4) + 8; // identify 已限制 n <= 100
    if (used < n) break;
    if (checksum(buffer + 2, n - 4) != u16(buffer + n - 2)) {
      ++checksumErrors;
      resync();
      continue;
    }
    used = 0;
    if ((kind == Message::Ack || kind == Message::Nak) && buffer[6] != 0x06) break;
    if (kind == Message::Port && buffer[6] != 1) break;
    return kind;
  }
  return Message::None;
}

Fix Parser::fix() const {
  const auto *p = buffer + 6;
  constexpr float angleScale = Units::toRadians(1e-5f);
  Fix f{};
  f.towMs = u32(p);
  f.utcDate = u16(p + 4) * 10000u + p[6] * 100u + p[7];
  f.utcHms = p[8] * 10000u + p[9] * 100u + p[10];
  f.nano = i32(p + 16);
  f.utcValid = (p[11] & 7) == 7 && p[6] >= 1 && p[6] <= 12 && p[7] >= 1 && p[7] <= 31 &&
               p[8] < 24 && p[9] < 60 && p[10] <= 60;
  f.fixType = p[20];
  f.fixOk = p[21] & 1;
  f.satellites = p[23];
  f.lonE7 = i32(p + 24);
  f.latE7 = i32(p + 28);
  f.hMsl = i32(p + 36) * 0.001f;
  f.hAcc = u32(p + 40) * 0.001f;
  f.vAcc = u32(p + 44) * 0.001f;
  for (unsigned i = 0; i < 3; ++i) f.velocity[i] = i32(p + 48 + 4*i) * 0.001f;
  f.groundSpeed = i32(p + 60) * 0.001f;
  f.course = i32(p + 64) * angleScale;
  f.sAcc = u32(p + 68) * 0.001f;
  f.courseAcc = u32(p + 72) * angleScale;
  f.pdop = u16(p + 76) * 0.01f;
  f.courseValid = f.fixOk && f.groundSpeed > 0.5f && f.groundSpeed > 2 * f.sAcc &&
                  f.courseAcc < Units::toRadians(45.0f);
  return f;
}
} // namespace Gps::Ubx
#endif
