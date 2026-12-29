#pragma once
#include <Arduino.h>
#include <FreeRTOS.h>

inline unsigned busLocks = 0;
class Wire1Lock {
public:
  Wire1Lock() {
    assert(!criticalDepth);
    ++busLocks;
  }
};

struct PanelWire {
  uint8_t screen[1024]{}, buffer[17]{}, pagesSeen=0;
  unsigned bytes = 0, commands = 0, pos = 0, limit = 0, used = 0, clock = 100000;
  bool fail = false;
  void setClock(unsigned hz) { clock = hz; }
  void beginTransmission(int addr) {
    assert(addr == 0x3c && clock == 400000 && !criticalDepth);
    used = 0;
  }
  void write(uint8_t c) {
    assert(used < sizeof(buffer));
    buffer[used++] = c;
  }
  void write(const uint8_t *p, unsigned n) {
    for (unsigned i = 0; i < n; i++) write(p[i]);
  }
  int endTransmission() {
    if (fail) return 4;
    if (!buffer[0]) {
      assert(used == 7 && buffer[1] == 0x22 && buffer[2] == buffer[3] && buffer[3] < 8);
      pagesSeen |= 1u << buffer[2];
      assert(buffer[4] == 0x21 && buffer[5] <= buffer[6] && buffer[6] < 128);
      pos = 128 * buffer[2] + buffer[5];
      limit = 128 * buffer[2] + buffer[6] + 1;
      ++commands;
    } else {
      assert(buffer[0] == 0x40 && used > 1 && pos + used - 1 <= limit);
      for (unsigned i = 1; i < used; i++) screen[pos++] = buffer[i];
      bytes += used - 1;
    }
    return 0;
  }
};
inline PanelWire Wire1;
