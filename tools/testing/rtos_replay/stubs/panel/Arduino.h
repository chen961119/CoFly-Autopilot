#pragma once
#include "../Arduino.h"

// Only used by the HMI/calibration replay. Model pull-ups and the GPIO output latch.
constexpr int LOW = 0, HIGH = 1, OUTPUT = 2, INPUT_PULLUP = 3;
inline int pinModes[42], levels[42];
inline unsigned pinWrites[42];
inline void pinMode(int pin, int mode) {
  pinModes[pin] = mode;
  if (mode == INPUT_PULLUP) levels[pin] = HIGH;
}
inline void digitalWrite(int pin, int value) {
  ++pinWrites[pin];
  levels[pin] = value;
}
inline int digitalRead(int pin) { return levels[pin]; }
inline void delay(unsigned ms) { nowUs += ms * 1000; }
#define PROGMEM
#define FLASHMEM
#define F(text) text
