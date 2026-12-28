#pragma once
#include <Arduino.h>

// Only used by the BMI088 register-level replay. The two chips have separate CS lines.
constexpr int OUTPUT = 1, HIGH = 1, LOW = 0, MSBFIRST = 1, SPI_MODE3 = 3;
constexpr uint32_t ARM_DWT_CYCCNT = 0;
inline void pinMode(int, int) {}
inline void delay(unsigned ms) { nowUs += ms * 1000u; }
inline int selectedPin;
inline void digitalWrite(int pin, int value) { selectedPin = value ? 0 : pin; }
struct SPISettings { SPISettings(unsigned, unsigned, unsigned) {} };

struct MockSPI {
  uint8_t regs[2][128]{};
  int corruptSide = -1, corruptReg = -1, disconnected = -1;
  unsigned pos, reg;
  bool reading;
  void begin() {}
  void beginTransaction(SPISettings) { pos = 0; }
  void endTransaction() {}
  uint8_t transfer(uint8_t b) {
    assert(selectedPin == 10 || selectedPin == 37);
    const int side = selectedPin == 37;
    if (pos++ == 0) {
      reg = b & 0x7f;
      reading = b & 0x80;
      return 0;
    }
    if (disconnected == side) return 0xff;
    if (!reading) {
      regs[side][reg] = b;
      return 0;
    }
    if (!side && pos == 2) return 0xa5; // accelerometer dummy byte
    const auto address = reg++;
    uint8_t value = regs[side][address];
    if (side == 1 && address == 0x10) value |= 0x80;
    if (corruptSide == side && address == unsigned(corruptReg)) value ^= 1;
    return value;
  }
};
inline MockSPI SPI;
