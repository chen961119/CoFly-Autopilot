#pragma once
#include <Arduino.h>

struct PanelWire {
  void setClock(unsigned) {}
  void beginTransmission(int) {}
  void write(uint8_t) {}
  void write(const uint8_t *, unsigned) {}
  int endTransmission() { return 0; }
};
inline PanelWire Wire1;
