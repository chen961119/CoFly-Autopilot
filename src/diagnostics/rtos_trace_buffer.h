#pragma once

#include "diagnostics/rtos_trace.h"
#include <atomic>
#include <stdint.h>

namespace RtosTrace {
struct Record {
  uint32_t cycles;
  uint32_t data; // task:16 | priority:8 | event:8, or 24-bit loss count | CF_GAP
};
static_assert(sizeof(Record) == 8, "CFT1 layout");
static_assert(std::atomic<uint32_t>::is_always_lock_free, "Trace requires lock-free indices");

// The single-core kernel serializes task-list changes and switches. The sole
// consumer releases a span only after the card has finished reading it.
template<uint32_t Capacity>
class Buffer {
  static_assert(Capacity >= 4 && (Capacity & (Capacity - 1)) == 0, "Power of two");
  static constexpr uint32_t mask = Capacity - 1;
  Record *const data;
  std::atomic<uint32_t> head{0}, tail{0}, losses{0};
  uint32_t pending = 0;

public:
  explicit constexpr Buffer(Record *memory) : data(memory) {}
  void push(uint32_t cycles, uint32_t kind, uint32_t id, uint32_t priority, const char *name) {
    uint32_t pos = head.load(std::memory_order_relaxed);
    const uint32_t free = Capacity - (pos - tail.load(std::memory_order_acquire));
    const uint32_t needed = (kind == CF_CREATE ? 3u : 1u) + (pending ? 1u : 0u);
    if (free < needed || id > 0xffffu) {
      if (pending < 0xffffffu) ++pending;
      losses.store(losses.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
      return;
    }
    if (pending) {
      data[pos++ & mask] = {cycles, (pending << 8) | CF_GAP};
      pending = 0;
    }
    data[pos++ & mask] = {cycles, (id << 16) | (priority << 8) | kind};
    if (kind == CF_CREATE) {
      Record text[2]{};
      auto *dst = reinterpret_cast<unsigned char *>(text);
      for (unsigned i = 0; i < sizeof(text) && name[i]; ++i) dst[i] = name[i];
      data[pos++ & mask] = text[0];
      data[pos++ & mask] = text[1];
    }
    head.store(pos, std::memory_order_release);
  }

  uint32_t dropped() const { return losses.load(std::memory_order_relaxed); }
  uint32_t size() const {
    return head.load(std::memory_order_acquire) - tail.load(std::memory_order_relaxed);
  }
  const Record *span(uint32_t &length) const {
    const uint32_t start = tail.load(std::memory_order_relaxed) & mask;
    if (length > Capacity - start) length = Capacity - start;
    return data + start;
  }
  void consume(uint32_t n) {
    tail.store(tail.load(std::memory_order_relaxed) + n, std::memory_order_release);
  }
};
} // namespace RtosTrace
