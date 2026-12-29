#pragma once

#include <stdint.h>

namespace Oled {
enum class Page : uint8_t { Home, SD, Lock, Can, Imu, Radio, Air, Gps, Gcs };
enum class Layout : uint8_t { Home, Detail, Confirm, Message, Progress, Alert, Failure, Reason };

// Only pixels that can be seen on the current page contribute to this key.
// Each detail row uses two fields. Home uses the same storage for six values.
struct View {
  Layout layout{};
  Page page{};
  uint8_t selected{}, count{}, progress{};
  bool locked{}, yes{};
  char id{}, log[5]{};
  char fields[6][14]{};
};

void draw(const View &view, uint8_t *pixels);
uint8_t rowCount(Page page);
void statusPage(View &view);
void logLabel(View &view);
bool readyForCalibration(Page page);
} // namespace Oled
