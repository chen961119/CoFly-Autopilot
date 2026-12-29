#include "gps/gps.h"

#if USE_GPS_M8N && !COFLY_BUILD_HIL
#include "config/serial_config.h"
#include "gps/gps_filter.h"
#include "gps/ubx.h"
#include "system/uart_rx.h"
#include "tasks/shared_state.h"

namespace Gps {
namespace {
using Ubx::Command;
using Ubx::Message;
constexpr uint32_t rates[] = {initialBaud, 115200, 9600, 57600, 19200, 230400, 460800, 921600};
constexpr Command setup[] = {Command::Port, Command::Rate, Command::Navigation, Command::PVT};
constexpr unsigned steps = sizeof(setup) / sizeof(setup[0]);
constexpr uint32_t probeMs = 1400, ackMs = 350;

// 解析和滤波都归 GPS 线程。Logger 和地面站只读已发布的完整快照。
Ubx::Parser parser;
Filter filter;
Diagnostics stats{};
Sample published{};
Diagnostics publishedStats{};

enum class Phase { Search, Configure, Stream };
Phase phase = Phase::Search;
unsigned rateIndex = 0, step = 0, attempts = 0;
uint32_t since = 0;
bool probeSent = false, setupFailed = false;

bool send(const Ubx::Packet &packet) {
  if (GpsSerial.availableForWrite() < int(packet.size)) return false;
  return GpsSerial.write(packet.data, packet.size) == packet.size;
}

void advance(bool accepted, uint32_t ms) {
  if (!accepted) {
    ++stats.configErrors;
    setupFailed = true;
  }
  attempts = 0;
  if (++step == steps) {
    phase = Phase::Stream;
    stats.configured = !setupFailed;
    since = ms;
  }
}

void handle(Message kind, uint32_t ms) {
  if (kind == Message::PVT) {
    if (!filter.update(parser.fix(), ms)) {
      ++stats.outOfOrder;
      return;
    }
    ++stats.frames;
  }

  if (phase == Phase::Search &&
      (kind == Message::Port || kind == Message::PVT || kind == Message::Nmea)) {
    phase = Phase::Configure;
    step = attempts = 0;
    setupFailed = false;
  } else if (phase == Phase::Configure && attempts &&
             (kind == Message::Ack || kind == Message::Nak) && parser.acknowledged() == setup[step]) {
    advance(kind == Message::Ack, ms);
  }
}

uint32_t servicePort(uint32_t now) {
  if (phase == Phase::Configure) {
    if (attempts && now - since < ackMs) return ackMs - (now - since);
    if (attempts >= 2) advance(false, now); // 个别消息不支持时仍尝试启用 PVT
    if (phase == Phase::Configure) {
      if (!send(Ubx::configure(setup[step], stats.baud))) return 10;
      ++attempts;
      since = now;
      return ackMs;
    }
  }
  if (phase == Phase::Stream) {
    if (filter.sample().online) return timeoutMs - (now - filter.sample().receivedMs);
    if (now - since < timeoutMs) return timeoutMs - (now - since);
    // 掉电后可能恢复出厂 NMEA。先在最后成功的速率探测，再继续扫描。
    phase = Phase::Search;
    probeSent = stats.configured = false;
    parser.reset();
  }
  if (probeSent) {
    if (now - since < probeMs) return probeMs - (now - since);
    rateIndex = (rateIndex + 1) % (sizeof(rates) / sizeof(rates[0]));
    stats.baud = rates[rateIndex];
    UartRx::setGpsBaud(stats.baud);
    parser.reset();
    probeSent = false;
  }
  if (!send(Ubx::pollPort())) return 10;
  probeSent = true;
  since = now;
  return probeMs;
}
} // namespace

void receive(const uint8_t *data, unsigned size, uint32_t ms, bool damaged) {
  if (damaged) {
    parser.reset();
    return;
  }
  for (unsigned i = 0; i < size; ++i) {
    const auto kind = parser.push(data[i]);
    if (kind != Message::None) handle(kind, ms);
  }
}

uint32_t service() {
  UartRx::drain(FrameRx::Source::Gps);
  const uint32_t now = millis();
  filter.expire(now);
  uint32_t wait = servicePort(now);
  const auto &sample = filter.sample();
  if (sample.online) {
    const uint32_t expiry = timeoutMs - (now - sample.receivedMs);
    if (expiry < wait) wait = expiry;
  }
  stats.checksumErrors = parser.checksumErrors;
  stats.uartErrors = UartRx::errors(FrameRx::Source::Gps);
  SharedStateGuard guard;
  published = sample;
  publishedStats = stats;
  return wait;
}

Sample read(Diagnostics *diagnostics) {
  SharedStateGuard guard;
  if (diagnostics) *diagnostics = publishedStats;
  return published;
}
} // namespace Gps
#endif
