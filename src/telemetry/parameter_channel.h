#pragma once
#include <atomic>
#include <stddef.h>
#include <stdint.h>

// One producer and one consumer in each direction. Telemetry owns the port.
// Parameters or Storage lends its reply buffer until the last
// byte is accepted. The ready flags publish the non-atomic payloads.
struct ParameterChannel {
  static constexpr size_t capacity = 768;
  enum class ListFrame : uint8_t { None, Begin, Value, End };
  std::atomic<uint32_t> epoch{0}; // odd while connected
  char command[capacity];
  bool overflow;
  uint32_t commandEpoch;
  std::atomic<bool> commandReady{false};

  const char *reply;
  uint32_t replyEpoch;
  ListFrame listFrame = ListFrame::None; // published with replySize, owned until release
  std::atomic<size_t> replySize{0};
};

extern ParameterChannel usbParameters, x6Parameters, usbFiles;
