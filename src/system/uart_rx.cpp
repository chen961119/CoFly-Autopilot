#include "system/uart_rx.h"
#if !COFLY_BUILD_HIL
#include "config/serial_config.h"
#include "gps/gps.h"
#include "tasks/shared_state.h"
#include <atomic>
#include <cstring>
#ifndef COFLY_RX_REPLAY
#include <DMAChannel.h>
#else
#define DMAMEM
#endif

namespace UartRx {
namespace {
// One eDMA destination per UART. DMOD wraps at 2048 bytes independently of
// the 256-transfer major loop. Progress IRQs cover a stream with no idle gap.
constexpr unsigned ports = unsigned(Source::Usb), capacity = 2048, mask = capacity - 1;
constexpr unsigned depth = 64, progress = 128;
DMAMEM alignas(capacity) uint8_t storage[ports][capacity];
DMAMEM uint8_t staging[ports][capacity];

struct Event {
  uint32_t end, us, ms;
  uint16_t size;
  bool idle, damaged;
};
struct Receiver {
  Event events[depth]{};
  uint32_t head = 0, tail = 0, written = 0;
  std::atomic<uint32_t> faults{0};
  bool damaged = false, open = false;
  bool discontinuity = false; // consumer only, survives a preemption / budget boundary
#ifdef COFLY_RX_REPLAY
  unsigned offset = 0;
  unsigned position() const { return offset; }
#else
  DMAChannel dma{false};
  IMXRT_LPUART_t *uart = nullptr;
  unsigned position() const {
    return reinterpret_cast<uintptr_t>(dma.TCD->DADDR) & mask;
  }
#endif
  // UART and DMA interrupts have the same NVIC priority. The consumer holds a
  // short task critical section only while copying the event or sampling DADDR.
  uint32_t liveEnd() const { return written + ((position() - written) & mask); }
  void record(Source source, bool idle, bool error) {
    const uint32_t end = liveEnd();
    const unsigned n = end - written;
    if (error) {
      damaged = true;
      faults.fetch_add(1, std::memory_order_relaxed);
    }
    // Keep normal SBUS frames intact across a DMA watermark.
    if (!idle && n < 64) return;
    if (!n && !damaged && !open) return;
    open = !idle;
    events[head % depth] = {end, micros(), millis(), uint16_t(n), idle, damaged};
    written = end;
    ++head;
    if (idle) damaged = false;
    FrameRx::receivedFromISR(source);
  }
};
Receiver receivers[ports];

void copySpan(uint8_t *dest, uint8_t *src, unsigned count) {
  if (!count) return;
#ifndef COFLY_RX_REPLAY
  // No other data shares these cache lines. DMA is the only writer.
  const auto first = reinterpret_cast<uintptr_t>(src) & ~uintptr_t(31);
  const auto last = (reinterpret_cast<uintptr_t>(src) + count + 31) & ~uintptr_t(31);
  arm_dcache_delete(reinterpret_cast<void *>(first), last - first);
#endif
  std::memcpy(dest, src, count);
}

#ifndef COFLY_RX_REPLAY
std::atomic<bool> usbWake{false};
constexpr uint32_t errorsMask = LPUART_STAT_OR | LPUART_STAT_NF | LPUART_STAT_FE | LPUART_STAT_PF;
constexpr uint32_t statusConfig = LPUART_STAT_MSBF | LPUART_STAT_RXINV | LPUART_STAT_RWUID |
                                  LPUART_STAT_BRK13 | LPUART_STAT_LBKDE;

template<Source source>
void progressIrq() {
  auto &rx = receivers[unsigned(source)];
  rx.dma.clearInterrupt();
  rx.record(source, false, (rx.uart->STAT & errorsMask) != 0);
  asm volatile("dsb" ::: "memory");
}

template<Source source>
bool start(IMXRT_LPUART_t &uart, IRQ_NUMBER_t irq, uint8_t request) {
  auto &rx = receivers[unsigned(source)];
  auto &dma = rx.dma;
  dma.begin();
  if (!dma.TCD) return false;
  rx.uart = &uart;
  auto *buffer = storage[unsigned(source)];
  arm_dcache_flush_delete(buffer, capacity);
  dma.source(*reinterpret_cast<volatile uint8_t *>(&uart.DATA));
  dma.destinationCircular(buffer, capacity);
  dma.transferCount(progress * 2);
  dma.triggerAtHardwareEvent(request);
  dma.interruptAtHalf();
  dma.interruptAtCompletion();
  dma.attachInterrupt(progressIrq<source>, irqPriority);
  // Configure once, before any application writes. Keep all format, polarity
  // (inverted SBUS), TX FIFO and core transmit interrupt settings intact.
  SharedStateGuard guard;
  const uint32_t ctrl = uart.CTRL;
  uart.CTRL = ctrl & ~(LPUART_CTRL_RE | LPUART_CTRL_TE | LPUART_CTRL_ILIE | LPUART_CTRL_RIE);
  uart.WATER &= ~LPUART_WATER_RXWATER(3);
  uart.FIFO |= LPUART_FIFO_RXFLUSH;
  uart.STAT = (uart.STAT & statusConfig) | errorsMask | LPUART_STAT_IDLE;
  uart.BAUD |= LPUART_BAUD_RDMAE;
  NVIC_SET_PRIORITY(irq, irqPriority);
  dma.enable();
  uart.CTRL = (ctrl & ~LPUART_CTRL_RIE) | LPUART_CTRL_ILIE | LPUART_CTRL_ORIE |
              LPUART_CTRL_NEIE | LPUART_CTRL_FEIE | LPUART_CTRL_PEIE;
  return true;
}
#endif
} // namespace

#ifndef COFLY_RX_REPLAY
bool begin(bool master) {
  static_assert(&TelemetrySerial == &Serial8);
  if (!start<Source::X6>(IMXRT_LPUART5, IRQ_LPUART5, DMAMUX_SOURCE_LPUART5_RX)) return false;
#if USE_GPS_M8N
  static_assert(&GpsSerial == &Serial7);
  static uint8_t gpsTx[64]; // CFG-NAV5 一帧 44 B，超过默认串口可用的 39 B。
  GpsSerial.begin(Gps::initialBaud);
  GpsSerial.addMemoryForWrite(gpsTx, sizeof(gpsTx));
  if (!start<Source::Gps>(IMXRT_LPUART7, IRQ_LPUART7, DMAMUX_SOURCE_LPUART7_RX)) return false;
#endif
#if defined(USE_SBUS_RX)
  static_assert(&SbusSerial == &Serial1 || &SbusSerial == &Serial2,
                "Select Serial1 (5GTR1) or Serial2 (H1) for SBUS in serial_config.h");
  if (master) {
    if constexpr (&SbusSerial == &Serial1)
      return start<Source::Radio>(IMXRT_LPUART6, IRQ_LPUART6, DMAMUX_SOURCE_LPUART6_RX);
    else
      return start<Source::Radio>(IMXRT_LPUART4, IRQ_LPUART4, DMAMUX_SOURCE_LPUART4_RX);
  }
#endif
  return true;
}

#if USE_GPS_M8N
// 只改 UART7 分频，保留 DMA、IRQ 和环形缓冲区。与 Teensy 4.x 内核相同的 24 MHz 时钟。
void setGpsBaud(uint32_t baud) {
  const uint32_t osr = baud <= 38400 ? 25u : 13u;
  const uint32_t divisor = (24000000u + baud * osr / 2) / (baud * osr);
  auto &rx = receivers[unsigned(Source::Gps)];
  auto &uart = *rx.uart;
  SharedStateGuard guard;
  const uint32_t control = uart.CTRL;
  uart.CTRL = control & ~(LPUART_CTRL_RE | LPUART_CTRL_TE);
  uart.BAUD = LPUART_BAUD_RDMAE | LPUART_BAUD_OSR(osr - 1) | LPUART_BAUD_SBR(divisor);
  uart.FIFO |= LPUART_FIFO_RXFLUSH;
  uart.STAT = errorsMask | LPUART_STAT_IDLE;
  rx.tail = rx.head;
  rx.written = rx.liveEnd();
  rx.open = rx.damaged = rx.discontinuity = false;
  uart.CTRL = control;
}
#endif

void pendUsbWake() {
  usbWake.store(true, std::memory_order_release);
  NVIC_SET_PENDING(IRQ_LPUART5);
}

extern "C" void coflyUartDmaIrq(void *serial) {
  Source source;
  if (serial == &TelemetrySerial) source = Source::X6;
#if USE_GPS_M8N
  else if (serial == &GpsSerial) source = Source::Gps;
#endif
  else if (serial == &SbusSerial) source = Source::Radio;
  else return;
  auto &rx = receivers[unsigned(source)];
  if (!rx.uart) return;
  const uint32_t status = rx.uart->STAT;
  if (status & (errorsMask | LPUART_STAT_IDLE)) {
    // W1C only the observed flags. In particular do not clear SBUS RXINV.
    rx.uart->STAT = status & (statusConfig | errorsMask | LPUART_STAT_IDLE);
    rx.record(source, status & LPUART_STAT_IDLE, status & errorsMask);
    asm volatile("dsb" ::: "memory");
  }
  if (source == Source::X6 && usbWake.exchange(false, std::memory_order_acq_rel))
    FrameRx::receivedFromISR(Source::X6);
}
#else
#if USE_GPS_M8N
void setGpsBaud(uint32_t baud) { GpsSerial.begin(baud); }
#endif
void inject(Source source, const uint8_t *data, unsigned count, bool idle, bool error) {
  auto &rx = receivers[unsigned(source)];
  for (unsigned i = 0; i < count; ++i) {
    storage[unsigned(source)][rx.offset] = data[i];
    rx.offset = (rx.offset + 1) & mask;
    if (rx.offset % progress == 0) rx.record(source, false, error);
  }
  if (idle || error) rx.record(source, idle, error);
}
#endif

uint32_t errors(Source source) { return receivers[unsigned(source)].faults.load(); }

void drain(Source source) {
  const unsigned index = unsigned(source);
  auto &rx = receivers[index];
  auto *copy = staging[index];
  // Only the Telemetry task reads X6. Finish the previous staged burst before
  // reusing its buffer, even if DMA has since wrapped.
  static unsigned x6Offset = 0, x6Size = 0;
  static uint32_t x6Us = 0;
  if (source == Source::X6 && x6Offset < x6Size) {
    x6Offset += FrameRx::consume(source, copy + x6Offset, x6Size - x6Offset, x6Us, 0, false, false);
    if (x6Offset < x6Size) return;
  }
  // Bound the work per wake. A notification arriving while draining is retained.
  uint32_t remaining;
  {
    SharedStateGuard guard;
    remaining = rx.head - rx.tail;
  }
  auto &discontinuity = rx.discontinuity;
  for (unsigned budget = depth; remaining && budget; --budget) {
    Event event;
    {
      SharedStateGuard guard;
      const uint32_t pending = rx.head - rx.tail;
      if (pending > depth) {
        rx.tail = rx.head - depth;
        remaining = depth;
        discontinuity = true;
      }
      event = rx.events[rx.tail++ % depth];
    }
    --remaining;
    const unsigned start = (event.end - event.size) & mask;
    const unsigned first = event.size < capacity - start ? event.size : capacity - start;
    copySpan(copy, storage[index] + start, first);
    copySpan(copy + first, storage[index], event.size - first);
    // A task may have been preempted during either copy, even by many wraps.
    {
      SharedStateGuard guard;
      if (rx.liveEnd() - (event.end - event.size) > capacity) {
        discontinuity = true;
        continue;
      }
    }
    if (discontinuity) {
      rx.faults.fetch_add(1, std::memory_order_relaxed);
      FrameRx::consume(source, nullptr, 0, event.us, event.ms, false, true);
      discontinuity = false;
    }
    const unsigned used = FrameRx::consume(source, copy, event.size, event.us, event.ms,
                                           event.idle, event.damaged);
    if (used < event.size) {
      x6Offset = used;
      x6Size = event.size;
      x6Us = event.us;
      return;
    }
  }
}
} // namespace UartRx
#endif
