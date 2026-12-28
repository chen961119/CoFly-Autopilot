#pragma once

#include <Arduino.h>
#include <Wire.h>

constexpr float PSI_to_Pa = 6894.7f;

struct MS4525_paramt {
  float pressure;       // psi
  float temperature;    // °C
  float pressure_drift; // psi
};

class MS4525read_Task {
public:
  // Wire2 由 Startup 配置，构造时不访问硬件。
  explicit MS4525read_Task(TwoWire &wire) : bus(wire) {}
  bool probe();
  bool readMS4525();

  MS4525_paramt MS4525_param{};
  uint8_t lastReadBytes = 0, lastStatus = 0xff;
  uint16_t lastPressureCounts = 0;
  bool lastReadOk = false, receivedAny = false;
  uint32_t successfulReads = 0, failedReads = 0;
  uint32_t staleReads = 0, statusErrors = 0, railErrors = 0, pairErrors = 0, lateReads = 0;

private:
  struct Frame {
    uint16_t pressure, temperature;
    uint8_t status;
  };
  bool fetch(Frame &frame);
  TwoWire &bus;
};
