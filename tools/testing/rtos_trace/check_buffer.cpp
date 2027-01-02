// Host test for the exact firmware record writer. Produce a compact CFT1 fixture.
#include "diagnostics/rtos_trace_buffer.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

int main(int argc, char **argv) {
  assert(argc == 2);
  // New kernel task names still occupy exactly two CFT1 payload records.
  {
    RtosTrace::Record slots[8];
    RtosTrace::Buffer<8> names(slots);
    names.push(0, CF_CREATE, 1, 8, "ImuBasedControl");
    names.push(0, CF_CREATE, 2, 7, "AirspeedBasedControl");
    assert(names.size() == 6);
    assert(!std::memcmp(&slots[1], "ImuBasedControl", 16));
    assert(!std::memcmp(&slots[4], "AirspeedBasedCon", 16));
  }
  FILE *out = fopen(argv[1], "wb");
  assert(out);
  const uint32_t header[128] = {0x31544643, 600000000};
  assert(fwrite(header, sizeof(header), 1, out) == 1);
  RtosTrace::Record storage[8];
  RtosTrace::Buffer<8> q(storage);
  auto drain = [&] {
    while (q.size()) {
      uint32_t n = q.size();
      const auto *s = q.span(n);
      assert(fwrite(s, sizeof(*s), n, out) == n);
      q.consume(n);
    }
  };
  auto log = [&](uint32_t us, uint32_t kind, uint32_t id = 1, const char *name = nullptr) {
    const uint32_t start = UINT32_MAX - 6000;
    q.push(start + us * 600, kind, id, id == 1 ? 4 : 8, name);
  };
  log(0, CF_CREATE, 1, "Radio");
  log(1, CF_READY);
  log(4, CF_IN);
  log(12, CF_RUNNABLE);
  drain();
  // Three-slot CREATE straddles the end of the ring.
  log(13, CF_CREATE, 2, "IMUSensor");
  log(14, CF_READY, 2);
  log(16, CF_IN, 2);
  log(44, CF_BLOCKED, 2);
  log(48, CF_IN);
  log(54, CF_BLOCKED);
  assert(q.size() == 8 && !q.dropped());
  drain();
  log(70, CF_READY);
  log(72, CF_IN);
  log(78, CF_BLOCKED);
  log(86, CF_READY);
  log(88, CF_IN);
  log(94, CF_RUNNABLE);
  log(96, CF_READY, 2);
  log(100, CF_CREATE, 3, "NoRoom");
  assert(q.size() == 7 && q.dropped() == 1);
  log(102, CF_IN, 2);
  assert(q.size() == 7 && q.dropped() == 2);
  drain();
  log(120, CF_BLOCKED, 2);
  log(124, CF_IN);
  log(128, CF_BLOCKED);
  log(130, CF_DELETE);
  log(140, CF_END, 0);
  drain();
  assert(fclose(out) == 0);
}
