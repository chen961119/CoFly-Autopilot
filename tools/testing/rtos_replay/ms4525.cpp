#include "air_sensor/airspeed_sensor.h"
#include <cstdio>

int main() {
  TwoWire bus;
  AirspeedSensor sensor(bus);
  using Bytes = std::vector<uint8_t>;
  const Bytes normal{0x1f,0xff,0x60,0}, stale{0x9f,0xff,0x60,0}, next{0x20,0,0x60,0};
  const Bytes rail{0x1f,0xff,0xff,0xff};
  bus.frames = {stale, normal, stale, normal, next};
  assert(sensor.probe() && !sensor.lastReadOk);
  assert(sensor.readMS4525() && sensor.lastReadOk && sensor.lastStatus == 0);
  assert(sensor.readMS4525() && sensor.lastPressureCounts == 8191);
  assert(sensor.successfulReads == 2 && sensor.staleReads == 0);
  const auto accepted = sensor.MS4525_param;
  assert(std::fabs(accepted.pressure + .5f / 6553.2f) < 1.e-7f);
  assert(std::fabs(accepted.temperature - (768.f * 200.f / 2047.f - 50.f)) < 1.e-5f);

  // Captured all-ones temperatures, pressure rails, stale, command/fault,
  // mismatched pressure and temperature, and short reads in either transaction.
  bus.frames = {rail, {0x1f,0xce,0xff,0xff}, normal, rail,
                {0,0,0x60,0}, {0x3f,0xff,0x60,0}, {0x20,0,0,0},
                stale, {0x60,0,0x60,0}, normal, {0xe0,0,0x60,0},
                normal, {0x21,0,0x60,0}, normal, {0x20,0,0x80,0}, {0x1f}, normal, {}};
  while (!bus.frames.empty()) {
    assert(!sensor.readMS4525() && !sensor.lastReadOk);
    assert(sensor.MS4525_param.pressure == accepted.pressure);
    assert(sensor.MS4525_param.temperature == accepted.temperature);
  }
  assert(sensor.receivedAny && !sensor.lastReadBytes);
  assert(sensor.railErrors == 6 && sensor.statusErrors == 2 && sensor.staleReads == 1);
  assert(sensor.failedReads == 2 && sensor.pairErrors == 2 && sensor.successfulReads == 2);
  // A one-count temperature mismatch is enough to reject both stale and new second frames.
  bus.frames = {next, {0xa0,0,0x60,0x20}, next, {0x20,0,0x60,0x20}, next, stale};
  assert(!sensor.readMS4525() && !sensor.readMS4525() && sensor.pairErrors == 4);
  bus.transferUs = 10000;
  nowUs = 0xfffff000u;
  assert(!sensor.readMS4525() && sensor.lateReads == 1 && !sensor.lastReadOk);
  assert(sensor.lastPressureCounts == 8191 && sensor.successfulReads == 2);
  assert(sensor.MS4525_param.pressure == accepted.pressure);
  bus.transferUs = 9999;
  bus.frames = {normal, stale};
  assert(sensor.readMS4525() && sensor.successfulReads == 3);
  bus.transferUs = 480;
  bus.frames = {rail, stale, normal, rail};
  for (unsigned i = 0; i < 400; ++i) {
    bus.frames.push_back(normal);
    bus.frames.push_back(stale);
  }
  nowUs = 0xfff00000u;
  const uint32_t start = nowUs;
  assert(sensor.calibrateZero() && sensor.successfulReads == 403 && bus.frames.empty());
  assert(nowUs - start >= 2000000u && nowUs - start < 2020000u);
  assert(sensor.MS4525_param.pressure_drift == accepted.pressure);
  bus.frames = {{}, {}, {}};
  assert(!sensor.calibrateZero() && !sensor.receivedAny);
  bus.frames.assign(500, stale);
  assert(!sensor.calibrateZero() && sensor.staleReads >= 500);
  assert(sensor.MS4525_param.pressure_drift == accepted.pressure);
  puts("MS4525 frame validation and zero calibration passed");
}
