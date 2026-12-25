#include "sensors/imu_sampling.h"
#include <SPI.h>
#include <cstdio>

int main() {
  SPI.regs[0][0] = 0x1e;
  SPI.regs[1][0] = 0x0f;
  assert(Imu::initialize());
  assert(SPI.regs[0][0x40] == 0xac && SPI.regs[0][0x41] == 1);
  assert(SPI.regs[1][0x10] == 1 && SPI.regs[1][0x0f] == 0);
  for (int side = 0; side < 2; ++side) {
    SPI.disconnected = side;
    assert(!Imu::initialize());
    SPI.disconnected = -1;
    assert(Imu::initialize());
  }
  const int faults[][2] = {{0,0}, {1,0}, {0,0x7d}, {0,0x7c}, {0,0x40}, {0,0x41}, {1,0x0f}, {1,0x10}};
  for (const auto &fault : faults) {
    SPI.corruptSide = fault[0];
    SPI.corruptReg = fault[1];
    assert(!Imu::initialize());
    SPI.corruptSide = -1;
    assert(Imu::initialize());
  }
  Imu::RawAxes a{}, g{};
  SPI.corruptSide = 1;
  SPI.corruptReg = 0;
  assert(!Imu::readDirect(a, g, true) && Imu::readDirect(a, g, false));
  puts("OK BMI088 SPI: disconnect, ID, power, rate, range, gyro read-only bit and retry");
}
