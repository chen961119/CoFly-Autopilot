#pragma once
#include <stdio.h>
#include "parameters/parameter_registry.h"
#include "telemetry/x6_wire.h"

namespace X6 {
// One snapshot owned by Parameters. Retries use the same request ID, never
// live values. A later READ replaces it. 0xfffe / 0xffff repeat BEGIN / END.
struct ParameterTransfer {
  const FlightParameter *registry = nullptr;
  uint16_t count = 0;
  uint32_t schema = 0, checksum = 0, request = 0;
  bool cached = false, ready = false;
  uint16_t matched = 0, defaults = 0, skipped = 0;
  const char *state = "";
  const double *values = nullptr;

  static uint32_t bits(const FlightParameter &p, double value) {
    if (p.integer) return uint32_t(int32_t(value));
    const float f = float(value);
    uint32_t b;
    memcpy(&b, &f, 4);
    return b;
  }
  // CRC32 covers the exact concatenation of definitions, without live values.
  template<class Sink> void describe(Sink &w, unsigned index) const {
    const auto &p = registry[index];
    w.put16(index);
    w.byte(bool(p.integer) | ((p.storage==ParameterStorage::EEPROM) << 1) |
           ((p.effect==ParameterEffect::Reboot) << 2) | (p.readOnly << 3));
    w.put32(bits(p,p.minimum));
    w.put32(bits(p,p.maximum));
    w.string(p.name); w.string(p.group); w.string(p.description);
  }
  struct Hash {
    uint32_t crc = 0xffffffff;
    void byte(uint8_t v) { crc = extend(crc,&v,1); }
    void put16(uint16_t v) { byte(v); byte(v>>8); }
    void put32(uint32_t v) { put16(v); put16(v>>16); }
    void string(const char *s) { byte(strlen(s)); crc = extend(crc,s,strlen(s)); }
  };
  void initialize(const FlightParameter *table, size_t size) {
    registry = table;
    count = size;
    request = 0;
    Hash h;
    for (unsigned i=0; i<count; ++i) describe(h,i);
    schema = ~h.crc;
  }
  void capture(uint32_t id, bool useCache, double *snapshot) {
    request = id;
    cached = useCache;
    values = snapshot;
    Hash h;
    for (unsigned i=0; i<count; ++i) {
      snapshot[i] = registry[i].read();
      h.put32(bits(registry[i],snapshot[i]));
    }
    checksum = ~h.crc;
  }
  size_t frame(char *dest, size_t capacity, unsigned offset) const {
    if (offset == 0xfffe) {
      Writer w(dest,capacity,Begin,request);
      w.put32(schema); w.put16(count); w.byte(cached); w.byte(ready);
      w.put16(matched); w.put16(defaults); w.put16(skipped); w.byte(MAX_PARAMETER_NAME);
      w.string(state);
      return w.finish();
    }
    if (offset == 0xffff) {
      Writer w(dest,capacity,End,request);
      w.put16(count); w.put32(checksum);
      return w.finish();
    }
    if (offset >= count) return 0;
    Writer w(dest,capacity,cached ? Batch : Definition,request);
    if (cached) w.put16(offset);
    else describe(w,offset);
    const unsigned limit = offset + (cached ? batchSize : 1);
    for (unsigned i=offset; i<count && i<limit; ++i)
      w.put32(bits(registry[i],values[i]));
    return w.finish();
  }
};

// Rare operations use a typed command and length-prefixed arguments. Keep a
// single implementation of validation, flight locks and storage transactions.
inline bool command(uint8_t type, uint32_t id, const uint8_t *p, size_t n,
                    char *out, size_t size) {
  static const char *const names[] = {"GCS CAPS","GCS TIMES","GCS CALIBRATE","GCS CAL_STATUS",
    "GCS SENSOR_SET","GCS RC_MAP","GCS RC_SAVE","GCS REBOOT","PARAM RESET_SD","PARAM HELP","GCS SYNC"};
  if (type < Caps || type > ParamSync) return false;
  size_t used = snprintf(out,size,"%s %lu",names[type-Caps],(unsigned long)id);
  while (n) {
    const unsigned len = *p++; --n;
    if (!len || len>n || used+len+1>=size) return false;
    out[used++] = ' ';
    for (unsigned i=0; i<len; ++i) {
      if (*p<33 || *p>126) return false;
      out[used++] = *p++;
    }
    n -= len;
  }
  out[used] = 0;
  return true;
}
} // namespace X6
