#pragma once
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

inline uint32_t nowUs = 0;
inline void delayMicroseconds(unsigned us) { nowUs += us; }
inline uint32_t micros() { return nowUs; }
inline uint32_t millis() { return nowUs / 1000; }
constexpr double PI = 3.141592653589793;
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
class Print {
public:
  virtual size_t write(uint8_t) = 0;
  template<typename... T> void print(T...) {}
  template<typename... T> void println(T...) {}
  template<typename... T> void printf(T...) {}
};
struct Stream {
  bool connected = true;
  explicit operator bool() const { return connected; }
  template<typename... T> void printf(T...) {}
  template<typename... T> void println(T...) {}
  std::deque<uint8_t> rx;
  std::vector<uint8_t> tx;
  int freeBytes = 256;
  bool buffered = false;
  int available() const { return int(rx.size()); }
  int read() { assert(!rx.empty()); int b = rx.front(); rx.pop_front(); return b; }
  int availableForWrite() const { return freeBytes; }
  size_t write(const uint8_t *data, size_t size) {
    assert(size <= size_t(freeBytes));
    if (buffered) freeBytes -= int(size);
    tx.insert(tx.end(), data, data + size);
    return size;
  }
  void begin(unsigned long) {}
  void begin(unsigned long, unsigned) {}
  void addMemoryForRead(void *, size_t) {}
  void addMemoryForWrite(void *, size_t) {}
};
using HardwareSerial = Stream;
constexpr unsigned SERIAL_8E2_RXINV_TXINV = 0;
constexpr unsigned SERIAL_8N1 = 1;
inline Stream Serial, Serial1, Serial2, Serial3, Serial5, Serial8;
