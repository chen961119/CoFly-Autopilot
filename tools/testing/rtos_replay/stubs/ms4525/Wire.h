#pragma once
#include "Arduino.h"

inline void delay(unsigned long ms) { nowUs += 1000 * ms; }

class TwoWire {
public:
  std::deque<std::vector<uint8_t>> frames;
  uint32_t transferUs = 480;
  int requestFrom(uint8_t addr, uint8_t n) {
    assert(addr == 0x28 && n == 4 && !frames.empty());
    nowUs += transferUs;
    data = frames.front();
    frames.pop_front();
    index = 0;
    return n; // Even if fewer bytes are available, model a misleading return count.
  }
  int available() const { return int(data.size() - index); }
  int read() { return available() ? data[index++] : -1; }
private:
  std::vector<uint8_t> data;
  size_t index = 0;
};
