#pragma once
#include "system/frame_rx.h"

#if !COFLY_BUILD_HIL
namespace UartRx {
constexpr uint8_t irqPriority = 64;
using FrameRx::Source;
// After Serial.begin(), before the flight workers start. USB CDC has its own endpoint.
bool begin(bool master);
#if USE_GPS_M8N
void setGpsBaud(uint32_t baud);
#endif
void drain(Source source);
void pendUsbWake();
uint32_t errors(Source source);
#ifdef COFLY_RX_REPLAY
// Simulate DMA writes and the resulting idle / progress interrupt on the host.
void inject(Source source, const uint8_t *data, unsigned count, bool idle = true, bool error = false);
#endif
} // namespace UartRx
#endif
