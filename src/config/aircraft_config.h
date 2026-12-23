#pragma once
#include <stdint.h>

// 总数量是编译期配置，可直接作为数组长度；同一构型各机共用固件，仅编号进参数表。
#ifndef COFLY_AIRCRAFT_COUNT
#define COFLY_AIRCRAFT_COUNT 3
#endif
constexpr bool supportedAircraftCount(uint32_t count) {
  return count == 1 || count == 3 || count == 5 || count == 7;
}
static_assert(supportedAircraftCount(COFLY_AIRCRAFT_COUNT),
              "COFLY_AIRCRAFT_COUNT must be 1, 3, 5 or 7");

// Identity is an EEPROM boot parameter; active identity is latched.
extern int32_t aircraftIdParameter;
void activateAircraftConfiguration();
bool aircraftConfigurationValid();
int aircraftId();
constexpr int aircraftCount() { return COFLY_AIRCRAFT_COUNT; }
constexpr bool aircraftIsSingle() { return COFLY_AIRCRAFT_COUNT == 1; }
// A=0，左链 B、D、F，右链 C、E、G。子机 child 与父机组成第 child-1 段。
constexpr int rollSegmentParent(int child) { return child <= 2 ? 0 : child - 2; }
bool aircraftIsLeft();
bool aircraftIsRight();
bool validAircraftConfiguration(int id);
const char *aircraftName();
