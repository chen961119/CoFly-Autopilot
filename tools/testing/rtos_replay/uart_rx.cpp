// Exercise the firmware DMA cursor, event queue, task-side parsers and release
// order without using a UART, USB device or the RTOS on the host.
#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include <string>
#include "system/uart_rx.h"
using FrameRx::Source;
using UartRx::inject;

constexpr unsigned sourceCount = unsigned(Source::Can) + 1;
unsigned irq[sourceCount]{}, resumed[sourceCount]{};
void FrameRx::notifyFromISR(Source source) { ++irq[unsigned(source)]; }
void FrameRx::notifyAfterControl(Source source) {
  assert(criticalDepth == 0);
  ++resumed[unsigned(source)];
}
extern "C" void coflyUsbPacket(const uint8_t *, unsigned);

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
  enableNotifications();
  {
    ControlWindow active;
    receivedFromISR(Source::Can);
    receivedFromISR(Source::Can);
    assert(!irq[unsigned(Source::Can)] && !resumed[unsigned(Source::Can)]);
  }
  assert(resumed[unsigned(Source::Can)] == 1);
  resumed[unsigned(Source::Can)] = 0;
  receivedFromISR(Source::Can);
  assert(irq[unsigned(Source::Can)] == 1);
  irq[unsigned(Source::Can)] = 0;
  uint8_t buffer[FrameRx::SbusSize]{}, radio[25]{};
  radio[0] = 0x0f;
  radio[23] = 4;
  uint32_t stamp;
  nowUs = 90000;
  {
    ControlWindow outer;
    receivedFromISR(Source::Can);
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
  assert(resumed[unsigned(Source::Radio)] == 1 && resumed[unsigned(Source::Can)] == 1 && resumed[unsigned(Source::X6)] == 1);
  nowUs += 10000;
  assert(takeRadio(buffer, stamp) && stamp == 90000 && !memcmp(buffer, radio, 25));
  assert(lostFrames() == 1 && radioFrames() == 1);
  serviceTelemetry();
  expectLine(false, "GCS PING 1 0");

  inject(Source::Radio, radio, 25, true, true);
  assert(!takeRadio(buffer, stamp) && lostFrames() == 1);
  inject(Source::Radio, radio, 24);
  assert(!takeRadio(buffer, stamp));
  inject(Source::Radio, radio, 25);
  assert(takeRadio(buffer, stamp) && lostFrames() == 2);

  // Exercise DMA wrap and overflow on the remaining radio port.
  for (unsigned i = 0; i < 170; ++i) {
    inject(Source::Radio, radio, 25);
    assert(takeRadio(buffer, stamp));
  }
  for (unsigned i = 0; i < 120; ++i) inject(Source::Radio, radio, 25);
  assert(takeRadio(buffer, stamp) && UartRx::errors(Source::Radio));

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
