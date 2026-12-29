#pragma once
#include <stdint.h>
#include <stddef.h>
#include "config/hil_config.h"
#include "config/flight_config.h"

#if !COFLY_BUILD_HIL
namespace FrameRx {
// Usb 之前的每个端口都有独立 UART DMA 环。
enum class Source : uint8_t { Radio, X6,
#if USE_GPS_M8N
  Gps,
#endif
  Usb, Can };
constexpr unsigned SbusSize = 25;

void enableNotifications();
void notifyFromISR(Source source);
void notifyAfterControl(Source source);
// Leave DMA and IRQs enabled. Defer only RX task releases until the outermost
// control calculation completes, including a higher-priority nested controller.
class ControlWindow {
public:
  ControlWindow();
  ~ControlWindow();
  ControlWindow(const ControlWindow &) = delete;
  ControlWindow &operator=(const ControlWindow &) = delete;
};
// ISR only announces reception. Parsing always runs on the port's owner task.
void receivedFromISR(Source source);
// Only X6 may consume a prefix when its complete-line queue fills.
unsigned consume(Source source, const uint8_t *bytes, unsigned size, uint32_t us, uint32_t ms,
                 bool idle, bool damaged);
void serviceTelemetry();
void usbSession(bool connected);
uint32_t usbGeneration();
bool takeRadio(uint8_t *frame, uint32_t &receivedUs);
uint32_t radioFrames();
uint32_t lostFrames();
// USB 的完整行保留接收时的会话号，用于隔离回复。半行不会跨会话拼接。
bool takeLine(bool usb, char *dest, size_t &length, bool &overflow, uint32_t &epoch);
bool hasLine(bool usb);
uint32_t drops(Source source);
}
#endif
