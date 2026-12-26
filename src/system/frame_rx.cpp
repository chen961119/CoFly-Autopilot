#include "system/frame_rx.h"
#include "system/uart_rx.h"
#if !COFLY_BUILD_HIL
#include "telemetry/parameter_channel.h"
#include "config/serial_config.h"
#include "config/flight_config.h"
#include "system/rtos_sync.h"
#include <atomic>
#include <cstring>

namespace FrameRx {
namespace {
// Bounded queues for USB transfers and complete command lines.
template<class T, unsigned Depth>
struct Inbox {
  T *const slots;
  explicit constexpr Inbox(T *storage) : slots(storage) {}
  std::atomic<uint32_t> head{0}, tail{0}, overruns{0};
  bool push(const T &frame) {
    const auto pos = head.load(std::memory_order_relaxed);
    if (pos - tail.load(std::memory_order_acquire) == Depth) {
      overruns.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    slots[pos % Depth] = frame;
    head.store(pos + 1, std::memory_order_release);
    return true;
  }
  bool full() const { return head.load(std::memory_order_relaxed) - tail.load(std::memory_order_acquire) == Depth; }
  bool available() const { return head.load(std::memory_order_acquire) != tail.load(std::memory_order_relaxed); }
  const T &front() const { return slots[tail.load(std::memory_order_relaxed) % Depth]; }
  void pop() { tail.store(tail.load(std::memory_order_relaxed) + 1, std::memory_order_release); }
};
static_assert(std::atomic<uint32_t>::is_always_lock_free, "ISR counters must be lock free");
std::atomic<bool> enabled{false};
// Single-core: the two UART interrupt sources use the same, RTOS-safe priority.
// USB can run above the RTOS ceiling and never accesses these two variables.
volatile unsigned controlDepth = 0, deferred = 0;
std::atomic<uint32_t> usbEpoch{0};
struct Sbus {
  uint8_t latest[SbusSize]{};
  uint32_t stamp = 0;
  std::atomic<uint32_t> frames{0}, lost{0};
  bool pending = false, overlong = false;

  void accept(const uint8_t *frame, uint32_t now) {
    if (frame[0] != 0x0f || (frame[24] != 0 && (frame[24] & 0x0f) != 0x04)) return;
    frames.fetch_add(1, std::memory_order_relaxed);
    if (frame[23] & 4) lost.fetch_add(1, std::memory_order_relaxed);
    std::memcpy(latest, frame, SbusSize);
    stamp = now;
    pending = true;
  }
} sbus;

struct Packet {
  uint8_t bytes[CommandSize]{};
};
struct Link {
  Protocol protocol = Protocol::Disabled;
  Packet partial;
  unsigned used = 0;
  Packet latest;
  uint32_t receivedMs = 0, receivedUs = 0, sequence = 0;
  bool pending = false;
  std::atomic<uint32_t> overwritten{0};

  bool feed(uint8_t b, uint32_t ms, uint32_t us) {
    if (protocol == Protocol::Disabled) return false;
    const bool command = protocol == Protocol::Command;
    const unsigned length = command ? CommandSize : StateSize;
    const uint8_t tag = command ? 0x60 : 0x71;
    auto *p = partial.bytes;
    if (!used && b != 0x55) return false;
    if (used == 1 && b != tag) {
      used = b == 0x55 ? 1 : 0;
      return false;
    }
    p[used++] = b;
    if (used != length) return false;
    uint8_t sum = 0;
    for (unsigned i = 0; i < length-1; ++i) sum += p[i];
    if (sum == b && (command ? p[2] <= 1 : p[2] == uint8_t(protocol == Protocol::LeftState))) {
      used = 0;
      receivedMs = ms;
      receivedUs = us; // DMA event containing the frame tail.
      if (pending) overwritten.fetch_add(1, std::memory_order_relaxed);
      latest = partial;
      ++sequence;
      pending = true;
      return true;
    }
    // A damaged frame can consume the start of the following valid one.
    unsigned skip = 1;
    while (skip < used && (p[skip] != 0x55 || (skip+1 < used && p[skip+1] != tag))) ++skip;
    used -= skip;
    std::memmove(p, p + skip, used);
    return false;
  }
} links[2];

struct Line {
  char text[ParameterChannel::capacity];
  uint32_t epoch;
  size_t length;
  bool overflow;
  Line &operator=(const Line &other) {
    // Short commands only copy the bytes received, including the terminator.
    length = other.length;
    overflow = other.overflow;
    epoch = other.epoch;
    std::memcpy(text, other.text, length + 1);
    return *this;
  }
};
struct FramedPort {
  Line partial{};
  uint32_t last = 0;
  bool discard = false;
  Inbox<Line, 8> lines;
  const bool binary;
  constexpr FramedPort(Line *storage, bool x6) : lines(storage), binary(x6) {}
  bool delimiter(uint8_t b) const { return b == (binary ? 0 : '\n'); }
  void clear() { partial.length = 0; partial.overflow = false; }
  // Stop before the next line terminator if its destination is still occupied.
  // The caller owns the unread suffix until the task can resume it.
  unsigned feedBytes(const uint8_t *bytes, unsigned size, uint32_t now, uint32_t epoch) {
    for (unsigned i = 0; i < size; ++i) {
      if (delimiter(bytes[i]) && lines.full()) return i;
      feed(bytes[i], now, epoch);
    }
    return size;
  }
  bool feed(uint8_t b, uint32_t now, uint32_t epoch) {
    if (epoch != partial.epoch) discard = false;
    if (now - last > 2000000u || epoch != partial.epoch) clear();
    last = now;
    partial.epoch = epoch;
    if (discard) {
      if (delimiter(b)) discard = false;
      return false;
    }
    if (!binary && b == '\r') return false;
    if (delimiter(b)) {
      if (binary && !partial.length && !partial.overflow) return false;
      partial.text[partial.length] = 0;
      const bool queued = lines.push(partial);
      clear();
      return queued;
    }
    if ((!binary && ((b < 32 && b != '\t') || b > 126)) || partial.length == sizeof(partial.text)-1)
      partial.overflow = true;
    else if (!partial.overflow) partial.text[partial.length++] = char(b);
    return false;
  }
};
#ifdef DMAMEM
DMAMEM
#endif
Line lineStorage[2][8];

// CDC callback owns the producer. Hand the packet to Telemetry before the core
// recycles its USB transfer buffer. A missing packet invalidates the partial line.
struct UsbPacket {
  uint32_t epoch, us, serial;
  unsigned size;
  uint8_t bytes[512];
};
#ifdef DMAMEM
DMAMEM
#endif
UsbPacket usbPackets[16];
std::atomic<uint32_t> usbHead{0}, usbTail{0}, usbDrops{0};
uint32_t usbSerial = 0, usbConsumed = 0;
FramedPort text[2] = {{lineStorage[0], true}, {lineStorage[1], false}};
} // namespace

void configureLinks(Protocol left, Protocol right) {
  TaskCriticalSection guard;
  links[0].protocol = left;
  links[1].protocol = right;
}
void enableNotifications() { enabled.store(true, std::memory_order_release); }

ControlWindow::ControlWindow() {
  TaskCriticalSection guard;
  ++controlDepth;
}
ControlWindow::~ControlWindow() {
  unsigned ready;
  {
    TaskCriticalSection guard;
    if (--controlDepth) return;
    ready = deferred;
    deferred = 0;
  }
  if (ready & (1u << unsigned(Source::Radio))) notifyAfterControl(Source::Radio);
  // One Links wake drains both sides.
  if (ready & ((1u << unsigned(Source::Left)) | (1u << unsigned(Source::Right))))
    notifyAfterControl(Source::Left);
  if (ready & (1u << unsigned(Source::X6))) notifyAfterControl(Source::X6);
}

void receivedFromISR(Source source) {
  if (!enabled.load(std::memory_order_acquire)) return;
  if (source != Source::Usb && controlDepth) {
    deferred |= 1u << unsigned(source);
    return;
  }
  notifyFromISR(source);
}

// Called only by the consumer. An IDLE event delimits a UART burst, not a
// telemetry command. DMA progress alone must not cut a link frame in half.
unsigned consume(Source source, const uint8_t *bytes, unsigned size, uint32_t us, uint32_t ms,
                 bool idle, bool damaged) {
  if (source == Source::Radio) {
    // The 64-byte progress threshold never splits a normal 25-byte SBUS burst.
    // A truncated burst cannot borrow the start of the next one.
    if (idle && !damaged && !sbus.overlong && size == SbusSize) sbus.accept(bytes, us);
    sbus.overlong = !idle && size != 0;
    return size;
  }
  if (source == Source::X6) {
    auto &port = text[0];
    if (damaged) {
      port.clear();
      port.discard = true;
      return size;
    }
    return port.feedBytes(bytes, size, us, 0);
  }
  auto &link = links[source == Source::Right];
  if (!damaged)
    for (unsigned i = 0; i < size; ++i) link.feed(bytes[i], ms, us);
  if (idle || damaged) link.used = 0;
  return size;
}

void serviceTelemetry() {
  UartRx::drain(Source::X6);
  const auto stop = usbHead.load(std::memory_order_acquire);
  auto &port = text[1];
  // CDC 入口已经复制下来的字节按原会话组帧。队列满时保留包内游标，
  // 下一次调度从未消费处继续，避免一次长突发挤掉已接收的完整命令。
  static unsigned offset = 0;
  for (auto pos = usbTail.load(std::memory_order_relaxed); pos != stop; ++pos) {
    const auto &packet = usbPackets[pos % 16];
    const uint32_t expected = port.partial.epoch == packet.epoch ? usbConsumed + 1 : 1;
    if (!offset && packet.serial != expected) {
      port.clear();
      port.partial.epoch = packet.epoch;
      port.discard = true;
    }
    offset += port.feedBytes(packet.bytes + offset, packet.size - offset, packet.us, packet.epoch);
    if (offset < packet.size) return;
    offset = 0;
    usbConsumed = packet.serial;
    usbTail.store(pos + 1, std::memory_order_release);
  }
}

uint32_t usbGeneration() { return usbEpoch.load(); }
void usbSession(bool connected) {
  if (bool(usbGeneration() & 1u) == connected) return;
  if (connected) usbSerial = 0; // USB callbacks share one ISR. Detect even a missing first packet.
  usbEpoch.fetch_add(1);
  receivedFromISR(Source::Usb);
}

bool takeRadio(uint8_t *frame, uint32_t &receivedUs) {
  UartRx::drain(Source::Radio);
  if (!sbus.pending) return false;
  std::memcpy(frame, sbus.latest, SbusSize);
  receivedUs = sbus.stamp;
  sbus.pending = false;
  return true;
}
uint32_t radioFrames() { return sbus.frames.load(std::memory_order_relaxed); }
uint32_t lostFrames() { return sbus.lost.load(); }
bool takeLink(bool left, uint8_t *frame, unsigned size, uint32_t &receivedMs, uint32_t &sequence, uint32_t *receivedUs) {
  UartRx::drain(left ? Source::Left : Source::Right);
  auto &link = links[left ? 0 : 1];
  if (!link.pending || size != (link.protocol == Protocol::Command ? CommandSize : StateSize))
    return false;
  std::memcpy(frame, link.latest.bytes, size);
  receivedMs = link.receivedMs;
  if (receivedUs) *receivedUs = link.receivedUs;
  sequence = link.sequence;
  link.pending = false;
  return true;
}
bool hasLine(bool usb) { return text[usb].lines.available(); }
bool takeLine(bool usb, char *dest, size_t &length, bool &overflow, uint32_t &epoch) {
  auto &queue = text[usb].lines;
  if (!queue.available()) return false;
  const auto &line = queue.front();
  length = line.length;
  overflow = line.overflow;
  epoch = line.epoch;
  std::memcpy(dest, line.text, length + 1);
  queue.pop();
  return true;
}
uint32_t drops(Source source) {
  if (source == Source::Usb) return text[1].lines.overruns.load() + usbDrops.load();
  const auto errors = UartRx::errors(source);
  if (source == Source::Radio) return errors;
  if (source == Source::X6) return text[0].lines.overruns.load() + errors;
  return links[source == Source::Right].overwritten.load() + errors;
}

extern "C" void coflyUsbSession(int connected) { usbSession(connected != 0); }
extern "C" void coflyUsbPacket(const uint8_t *bytes, unsigned count) {
  const auto epoch = usbGeneration();
  if (!(epoch & 1u) || !count) return;
  const auto head = usbHead.load(std::memory_order_relaxed);
  ++usbSerial;
  if (head - usbTail.load(std::memory_order_acquire) == 16 || count > sizeof(UsbPacket::bytes)) {
    usbDrops.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  auto &packet = usbPackets[head % 16];
  packet.epoch = epoch;
  packet.us = micros();
  packet.serial = usbSerial;
  packet.size = count;
  std::memcpy(packet.bytes, bytes, count);
  usbHead.store(head + 1, std::memory_order_release);
  receivedFromISR(Source::Usb);
}
} // namespace FrameRx
#endif
