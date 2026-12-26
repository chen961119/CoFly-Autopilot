// Exercise the firmware DMA cursor, event queue, task-side parsers and release
// order without using a UART, USB device or the RTOS on the host.
#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include <string>
#include "system/uart_rx.h"
using FrameRx::Source;
using UartRx::inject;

unsigned irq[5]{}, resumed[5]{};
void FrameRx::notifyFromISR(Source source) { ++irq[unsigned(source)]; }
void FrameRx::notifyAfterControl(Source source) {
  assert(criticalDepth == 0);
  ++resumed[unsigned(source)];
}
extern "C" void coflyUsbPacket(const uint8_t *, unsigned);

static std::vector<uint8_t> packet(bool command, unsigned value) {
  std::vector<uint8_t> data(command ? FrameRx::CommandSize : FrameRx::StateSize);
  data[0] = 0x55;
  data[1] = command ? 0x60 : 0x71;
  data[2] = 1;
  data[3] = value;
  for (unsigned i = 0; i + 1 < data.size(); ++i) data.back() += data[i];
  return data;
}
static void text(bool usb, const std::string &data, bool error = false) {
  auto *bytes = reinterpret_cast<const uint8_t *>(data.data());
  if (usb) coflyUsbPacket(bytes, data.size());
  else {
    // X6 frames use NUL separators. The UART layer treats the payload as opaque.
    auto packet = data;
    for (auto &b : packet) if (b == '\n') b = '\0';
    inject(Source::X6, reinterpret_cast<const uint8_t *>(packet.data()), packet.size(), true, error);
  }
}
static void expectLine(bool usb, const std::string &expected) {
  char buf[768];
  bool overflow;
  size_t used;
  uint32_t epoch;
  assert(FrameRx::takeLine(usb, buf, used, overflow, epoch));
  assert(!overflow && expected == buf && expected.size() == used);
}

int main() {
  using namespace FrameRx;
  configureLinks(Protocol::LeftState, Protocol::Command);
  enableNotifications();
  uint8_t buffer[FrameRx::CommandSize]{}, radio[25]{};
  radio[0] = 0x0f;
  radio[23] = 4;
  const auto left = packet(false, 114), right = packet(true, 8);
  uint32_t stamp, seq, receivedUs;
  nowUs = 90000;
  {
    ControlWindow outer;
    inject(Source::Left, left.data(), left.size());
    inject(Source::Right, right.data(), right.size());
    {
      ControlWindow inner;
      inject(Source::Radio, radio, 3);
      inject(Source::Radio, radio, 25);
      text(false, "GCS PI");
      text(false, "NG 1 0\n");
    }
    for (auto v : irq) assert(!v);
    for (auto v : resumed) assert(!v);
    assert(!radioFrames() && !lostFrames() && !hasLine(false));
  }
  assert(resumed[0] == 1 && resumed[1] + resumed[2] == 1 && resumed[3] == 1);
  nowUs += 10000;
  assert(takeRadio(buffer, stamp) && stamp == 90000 && !memcmp(buffer, radio, 25));
  assert(lostFrames() == 1 && radioFrames() == 1);
  assert(takeLink(true, buffer, FrameRx::StateSize, stamp, seq, &receivedUs) && stamp == 90 && receivedUs == 90000 && seq == 1);
  assert(takeLink(false, buffer, FrameRx::CommandSize, stamp, seq, &receivedUs) && stamp == 90 && receivedUs == 90000 && seq == 1);
  serviceTelemetry();
  expectLine(false, "GCS PING 1 0");

  // The first three bytes of a truncated burst cannot consume the next packet.
  inject(Source::Left, left.data(), 3);
  inject(Source::Left, left.data(), FrameRx::StateSize);
  assert(takeLink(true, buffer, FrameRx::StateSize, stamp, seq) && !memcmp(buffer, left.data(), FrameRx::StateSize));
  assert(seq == 2 && !takeLink(true, buffer, FrameRx::StateSize, stamp, seq));
  inject(Source::Radio, radio, 25, true, true);
  assert(!takeRadio(buffer, stamp) && lostFrames() == 1);
  inject(Source::Radio, radio, 24);
  assert(!takeRadio(buffer, stamp));
  inject(Source::Radio, radio, 25);
  assert(takeRadio(buffer, stamp) && lostFrames() == 2);

  // No IDLE for hundreds of packets. Split across DMA progress IRQs and wraps.
  for (unsigned i = 0; i < 700; ++i) {
    const auto data = packet(true, i);
    inject(Source::Right, data.data(), data.size(), false);
    if (i % 9 == 8) takeLink(false, buffer, FrameRx::CommandSize, stamp, seq);
  }
  inject(Source::Right, right.data(), 0);
  assert(takeLink(false, buffer, FrameRx::CommandSize, stamp, seq) && seq == 701 && buffer[3] == uint8_t(699));
  assert(!UartRx::errors(Source::Right));
  // Delayed task loses both events and DMA bytes. No overwritten frame leaks.
  for (unsigned i = 0; i < 120; ++i) {
    const auto data = packet(false, i);
    inject(Source::Left, data.data(), data.size());
  }
  assert(takeLink(true, buffer, FrameRx::StateSize, stamp, seq) && buffer[3] == 119);
  assert(UartRx::errors(Source::Left) && !takeLink(true, buffer, FrameRx::StateSize, stamp, seq));
  inject(Source::Left, left.data(), FrameRx::StateSize, true, true);
  assert(!takeLink(true, buffer, FrameRx::StateSize, stamp, seq));
  inject(Source::Left, left.data(), FrameRx::StateSize);
  assert(takeLink(true, buffer, FrameRx::StateSize, stamp, seq) && buffer[3] == 114);

  // A damaged command must never join the next bytes into a valid write.
  text(false, "PARAM SET 8 trim ");
  text(false, "1", true);
  text(false, "500\nGCS CAPS 2\n");
  serviceTelemetry();
  expectLine(false, "GCS CAPS 2");
  assert(!hasLine(false));
  usbSession(true);
  text(true, "GCS PI");
  text(true, "NG 8 0\n");
  assert(!hasLine(true));
  serviceTelemetry();
  expectLine(true, "GCS PING 8 0");
  text(true, "PARAM SET 9 trim ");
  serviceTelemetry();
  for (int i = 0; i < 17; ++i) text(true, "0");
  serviceTelemetry();
  text(true, "123\nGCS CAPS 3\n");
  serviceTelemetry();
  assert(drops(Source::Usb) == 1);
  expectLine(true, "GCS CAPS 3");
  assert(!hasLine(true) && !criticalDepth);
  // Queue a packet, switch USB sessions before the worker runs and drain in order.
  const auto oldSession = usbGeneration();
  text(true, "GCS CAPS 41\nPARAM SET 42 trim ");
  usbSession(false);
  usbSession(true);
  text(true, "9\nGCS CAPS 43\n");
  serviceTelemetry();
  char line[768];
  uint32_t origin;
  size_t used;
  bool bad;
  assert(takeLine(true, line, used, bad, origin) && !bad && origin == oldSession);
  assert(std::string(line) == "GCS CAPS 41");
  expectLine(true, "9"); // no prefix from the old packet
  expectLine(true, "GCS CAPS 43");
  assert(!hasLine(true));
  std::string burst;
  for (int i = 0; i < 16; ++i) burst += "GCS CAPS " + std::to_string(i) + "\n";
  for (bool usb : {false, true}) {
    const auto source = usb ? Source::Usb : Source::X6;
    const auto before = drops(source);
    text(usb, burst);
    serviceTelemetry();
    text(usb, "PARAM SET 21 trim 1550\n");
    for (int i = 0; i < 16; ++i) {
      serviceTelemetry();
      expectLine(usb, "GCS CAPS " + std::to_string(i));
    }
    serviceTelemetry();
    expectLine(usb, "PARAM SET 21 trim 1550");
    assert(!hasLine(usb) && drops(source) == before);
  }
  puts("OK deferred RX, DMA wraps, IDLE, continuous packets, overrun, UART faults and USB loss");
}
