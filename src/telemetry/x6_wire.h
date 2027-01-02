#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// X6 v2: COBS(version, type, payload length, sequence/request, payload, CRC16) + 00.
// All integers and IEEE-754 floats are little endian. No packed C++ structures.
namespace X6 {
enum Type : uint8_t {
  Heartbeat=1, Data, Config, LinkStats, Ping, Tuning, DataReply, ConfigReply,
  Read=10, Begin, Definition, Batch, End, Repeat, Set, Ack, Storage, Response, LogError,
  Caps=32, Times, Calibrate, CalStatus, SensorSet, RcMap, RcSave, Reboot, ResetSD, Help, ParamSync
};
constexpr uint8_t version = 2;
constexpr unsigned batchSize = 10;
inline uint16_t u16(const uint8_t *p) { return p[0] | (uint16_t(p[1]) << 8); }
inline uint32_t u32(const uint8_t *p) { return u16(p) | (uint32_t(u16(p+2)) << 16); }
inline uint16_t crc16(uint16_t crc, uint8_t b) {
  crc ^= uint16_t(b) << 8;
  for (int i=0; i<8; ++i) crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
  return crc;
}
inline uint32_t extend(uint32_t crc, const void *bytes, size_t length) {
  const auto *p = static_cast<const uint8_t *>(bytes);
  while (length--) {
    crc ^= *p++;
    for (int i=0; i<8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
  }
  return crc;
}

// Reserve enough headroom for forward in-place COBS encoding.
class Writer {
  static constexpr size_t headroom = 8;
  uint8_t *out, *raw;
  size_t capacity, used = 0;
  bool failed = false;
public:
  Writer(char *dst, size_t size, Type kind, uint32_t id)
      : out(reinterpret_cast<uint8_t *>(dst)), raw(out+headroom), capacity(size) {
    byte(version); byte(kind); put16(0); put32(id);
  }
  void bytes(const void *p, size_t n) {
    if (used + n + headroom > capacity) { failed = true; return; }
    memcpy(raw + used, p, n);
    used += n;
  }
  void byte(uint8_t v) { bytes(&v, 1); }
  void put16(uint16_t v) { byte(v); byte(v >> 8); }
  void put32(uint32_t v) { put16(v); put16(v >> 16); }
  void real(float v) {
    uint32_t bits;
    static_assert(sizeof(v)==4, "X6 needs float32");
    memcpy(&bits, &v, 4);
    put32(bits);
  }
  void string(const char *s) {
    const size_t n = strlen(s);
    if (n > 255) { failed = true; return; }
    byte(n); bytes(s,n);
  }
  size_t finish() {
    if (failed || used < 8 || used > 1536) return 0;
    raw[2] = used-8;
    raw[3] = (used-8) >> 8;
    uint16_t check = 0xffff;
    for (size_t i=0; i<used; ++i) check = crc16(check,raw[i]);
    put16(check);
    if (failed) return 0;
    size_t code = 0, end = 1;
    for (size_t i=0; i<used; ++i) {
      const uint8_t v = raw[i];
      if (v) out[end++] = v;
      if (!v || end-code==255) {
        out[code] = end-code;
        code = end++;
      }
    }
    out[code] = end-code;
    out[end++] = 0;
    return end;
  }
};

inline bool decode(char *input, size_t &size) {
  auto *p = reinterpret_cast<uint8_t *>(input);
  size_t n = 0;
  for (size_t i=0; i<size;) {
    const unsigned code = p[i++];
    if (!code || i+code-1 > size) return false;
    for (unsigned k=1; k<code; ++k) p[n++] = p[i++];
    if (code < 255 && i<size) p[n++] = 0;
  }
  if (n < 10 || p[0]!=version || u16(p+2)!=n-10 || !u32(p+4)) return false;
  uint16_t check = 0xffff;
  for (size_t i=0; i<n-2; ++i) check = crc16(check,p[i]);
  if (check!=u16(p+n-2)) return false;
  size = n-2;
  return true;
}
} // namespace X6
