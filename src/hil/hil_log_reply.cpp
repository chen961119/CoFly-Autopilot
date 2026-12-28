#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_log_reply.h"
#include "logger/flight_service_sample.h"
#include "logger/flight_log_width.h"
#include <cstring>

namespace Hil {
namespace {
constexpr unsigned period = 20000 / HilConfig::StepUs;
static_assert(20000 % HilConfig::StepUs == 0 && period > 1, "50 Hz logger");
struct LogPayload {
  uint8_t bytes[HeaderBytes+4*FlightLogWidth+2];
  static_assert(sizeof(bytes)<=1024, "Increase host UDP receive width");
  size_t used;
  void append(uint32_t value) { put32(bytes+used, value); used+=4; }
  void number(float value) { putFloat(bytes+used, value); used+=4; }

  void capture(const FlightServiceSample &s) {
    used=HeaderBytes;
#define LOG_FIELD(v) number(s.v);
#define LOG_INT(v) append(static_cast<uint32_t>(s.v));
#define LOG_U32(v) LOG_INT(v)
#define LOG_NAMED(name,v,type) LOG_##type(v)
#define LOG_FLOAT(v) LOG_FIELD(v)
#define LOG_ARRAY(v,n) static_assert(sizeof(s.v)==4*n,"Log array width"); for (float value : s.v) number(value);
#include "logger/flight_log_fields.inc"
#undef LOG_FIELD
#undef LOG_FLOAT
#undef LOG_INT
#undef LOG_U32
#undef LOG_NAMED
#undef LOG_ARRAY
  }
};
}

ReplyView withFlightLog(const Frame &reply) {
  const auto *p=reply.bytes;
  if (p[3]!=uint8_t(Message::Committed) || u32(p+13)%period) return {p,reply.length};
  // Session 只回放本拍和上一拍，期间不会产生另一条 50 Hz 样本。
  static LogPayload row{};
  if (!row.used || u32(row.bytes+9)!=u32(p+9) || u32(row.bytes+13)!=u32(p+13)) {
    memcpy(row.bytes,p,HeaderBytes);
    row.capture(captureHilLogSample(false));
    put16(row.bytes+7,uint16_t(row.used-HeaderBytes));
    put16(row.bytes+row.used,crc16(row.bytes+2,row.used-2));
  }
  return {row.bytes,row.used+2};
}
}
#endif
