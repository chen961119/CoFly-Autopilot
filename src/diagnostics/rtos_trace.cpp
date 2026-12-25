#include "diagnostics/rtos_trace.h"
#if COFLY_RTOS_TRACE && !COFLY_BUILD_HIL
#include "diagnostics/rtos_trace_buffer.h"
#include <Arduino.h>
#include <SD.h>
#include "system/rtos_sync.h"

namespace {
constexpr uint32_t records = 16384;
DMAMEM alignas(32) RtosTrace::Record memory[records];
RtosTrace::Buffer<records> buffer(memory);
std::atomic<bool> recording{true}, error{false};
FsFile file;
uint32_t lastSync;

void fail() {
  recording.store(false);
  error.store(true);
  if (file) file.close();
}

bool writeRecords(uint32_t remaining) {
  while (remaining) {
    uint32_t n = remaining;
    const auto *start = buffer.span(n);
    const size_t bytes = n * sizeof(*start);
    if (file.write(start, bytes) != bytes) {
      fail();
      return false;
    }
    buffer.consume(n);
    remaining -= n;
  }
  return true;
}
} // namespace

// No filesystem, allocation, formatting, RTOS calls or waits in a kernel hook.
extern "C" void coflyTraceEvent(uint32_t kind, uint32_t task, uint32_t priority, const char *name) {
  if (recording.load(std::memory_order_relaxed))
    buffer.push(ARM_DWT_CYCCNT, kind, task, priority, name);
}

namespace RtosTrace {
bool active() { return recording.load(); }
bool failed() { return error.load(); }
uint32_t dropped() { return buffer.dropped(); }

void open(bool sdReady, unsigned logNumber) {
  if (!sdReady) { fail(); return; }
  char path[24];
  unsigned n = logNumber ? logNumber : 1;
  do {
    if (n > 9999) { fail(); return; }
    snprintf(path, sizeof(path), "trace%03u.bin", n++);
  } while (SD.exists(path));
  file = SD.sdfs.open(path, O_WRONLY | O_CREAT | O_EXCL);
  uint32_t header[128] = {0x31544643u, F_CPU_ACTUAL}; // CFT1, CPU clock, reserved
  if (!file || file.write(header, sizeof(header)) != sizeof(header) || !file.sync()) {
    fail();
    return;
  }
  lastSync = millis();
}

void service() {
  if (!active() || !file) return;
  // Only whole 512-byte sectors, at most 16 KiB per pass. Revisit the
  // other storage queues before draining another burst.
  uint32_t n = buffer.size() & ~63u;
  if (n && !writeRecords(n > 2048 ? 2048 : n)) return;
  if (millis() - lastSync >= 1000) {
    if (!file.sync()) { fail(); return; }
    lastSync = millis();
  }
}

void finish() {
  if (!active() || !file) return;
  uint32_t cycles;
  {
    TaskCriticalSection guard;
    recording.store(false);
    cycles = ARM_DWT_CYCCNT;
  }
  if (!writeRecords(buffer.size())) return;
  // Space is guaranteed even if the very last event had overflowed.
  buffer.push(cycles, CF_END, 0, 0, nullptr);
  if (!writeRecords(buffer.size())) return;
  if (!file.sync()) error.store(true);
  if (!file.close()) error.store(true);
}
} // namespace RtosTrace
#endif
