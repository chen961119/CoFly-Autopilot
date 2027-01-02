#pragma once
#include "config/aircraft_config.h"
#include "config/hil_config.h"
#if (!COFLY_BUILD_HIL || defined(COFLY_BUILD_SIL)) && COFLY_AIRCRAFT_COUNT == 3
#include "parameters/parameter_registry.h"
#include <atomic>

namespace ParameterSync {
// A parameter write carries no checkbox, board membership or revision.
struct Packet { uint32_t key, bits; };
static_assert(sizeof(Packet) == 8);
constexpr uint16_t canBase = 0x300;
constexpr size_t capacity = 32;
static_assert(capacity == 32 && PARAMETER_COUNT_LIMIT <= UINT16_MAX);
constexpr size_t maskBytes = (PARAMETER_COUNT_LIMIT + 3) / 4 + 1;
using Apply = bool (*)(size_t, double);

// Only Parameters owns the local RAM checklist. Incoming writes never enroll a key.
class LocalList {
public:
  void begin(const FlightParameter *registry, size_t size);
  bool ready() const { return count != 0; }
  bool selected(size_t i) const { return i < count && table[i].syncSlot; }
  bool eligible(size_t i) const { return i < count && table[i].syncKey; }
  bool full() const { return occupied == UINT32_MAX; }
  // Boot uses a null list only if there is no valid local file. An empty file
  // with zero keys represents an intentional opt-out, including flight_mode.
  void restore(const uint32_t *keys = nullptr, size_t size = 0);
  size_t snapshot(uint32_t (&keys)[capacity]) const;
  bool select(size_t i, bool enabled);
  // Called only for a confirmed local change or an explicit check.
  void queue(const FlightParameter &p) {
    if (p.syncSlot) toSend |= uint32_t{1} << (p.syncSlot-1);
  }
  bool receive(const Packet &data, Apply apply);
  bool next(Packet &out);
  void masks(char *allowed, char *checked, uint32_t &names) const;
private:
  const FlightParameter *table = nullptr;
  size_t count = 0, cursor = 0;
  uint16_t indices[capacity]{};
  uint32_t occupied = 0, toSend = 0;
  void add(size_t i);
};
extern LocalList local;

// Links and Parameters exchange only copies. Buffer bursts of distinct edits.
struct Mailboxes {
  Packet tx{};
  std::atomic<bool> pending{false};
  bool accept(const Packet &message);
  bool take(Packet &message);
  bool produce();
private:
  Packet rx[capacity]{};
  size_t head = 0, used = 0;
};
extern Mailboxes bus;
} // namespace ParameterSync
#endif
