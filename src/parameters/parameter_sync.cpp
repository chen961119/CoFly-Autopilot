#include "parameters/parameter_sync.h"
#if (!COFLY_BUILD_HIL || defined(COFLY_BUILD_SIL)) && COFLY_AIRCRAFT_COUNT == 3
#include "parameters/parameter_text.h"
#include "tasks/shared_state.h"
#include "telemetry/x6_wire.h"
#include <cstring>
#ifdef _MSC_VER
#include <intrin.h>
#endif

namespace ParameterSync {
LocalList local;
Mailboxes bus;
namespace {
// Only called with a nonempty mask. The desktop SIL also supports MSVC.
inline unsigned firstSlot(uint32_t mask) {
#ifdef _MSC_VER
  unsigned long slot;
  _BitScanForward(&slot, mask);
  return static_cast<unsigned>(slot);
#else
  return __builtin_ctz(mask);
#endif
}

uint32_t bitsOf(const FlightParameter &p) {
  uint32_t bits;
  if (p.integer) return static_cast<uint32_t>(*p.integer);
  memcpy(&bits, p.value, sizeof(bits));
  return bits;
}

uint32_t keyOf(const FlightParameter &p, const char *name) {
  // The operator chooses which SD values to share. readOnly governs PARAM SET only.
  if (p.storage == ParameterStorage::EEPROM) return 0;
  return ~X6::extend(X6::extend(0xffffffff, name, strlen(name)+1), p.type(), strlen(p.type()));
}
} // namespace

void LocalList::begin(const FlightParameter *registry, size_t size) {
  table = registry;
  occupied = toSend = 0;
  cursor = count = 0;
  if (!registry || !size || size > PARAMETER_COUNT_LIMIT) return;
  for (size_t i = 0; i < size; ++i) {
    const auto &p = table[i];
    p.syncSlot = 0;
    p.syncKey = keyOf(p, p.name);
    if (!p.syncKey) continue;
    for (size_t j = 0; j < i; ++j)
      if (table[j].syncKey == p.syncKey) return; // Ambiguous wire key.
  }
  count = size;
}

void LocalList::restore(const uint32_t *keys, size_t size) {
  // Called once after loading this board's actual values. Boot never transmits.
  for (size_t i = 0; i < count; ++i) {
    const auto &p = table[i];
    if (!eligible(i)) continue;
    bool include = !keys && !strcmp(p.name, "flight_mode");
    for (size_t k = 0; keys && k < size; ++k)
      if (keys[k] == p.syncKey) { include = true; break; }
    // Recognize a saved checkmark under the previous name at boot only.
    if (keys && !include && p.value) {
      for (const auto &field : ParameterText::renamedControlFields) {
        if (strcmp(p.name, field.name)) continue;
        const uint32_t previous = keyOf(p, field.oldName);
        for (size_t k = 0; k < size; ++k)
          if (keys[k] == previous) { include = true; break; }
      }
    }
    if (include && !full()) add(i);
  }
}

void LocalList::add(size_t i) {
  // A slot keeps its bit until deselected, so removing it cannot move a queued edit.
  const unsigned slot = firstSlot(~occupied); // caller checked !full()
  occupied |= uint32_t{1} << slot;
  indices[slot] = static_cast<uint16_t>(i);
  table[i].syncSlot = static_cast<uint8_t>(slot+1);
}

size_t LocalList::snapshot(uint32_t (&keys)[capacity]) const {
  SharedStateGuard guard;
  size_t n = 0;
  for (uint32_t mask = occupied; mask; mask &= mask-1)
    keys[n++] = table[indices[firstSlot(mask)]].syncKey;
  return n;
}

bool LocalList::select(size_t i, bool enabled) {
  SharedStateGuard guard;
  if (!eligible(i) || selected(i) == enabled) return false;
  const auto &p = table[i];
  if (enabled) {
    if (full()) return false;
    add(i);
    queue(p); // One immediate send, including an edit made before checking.
  } else {
    occupied &= ~(uint32_t{1} << (p.syncSlot-1));
    toSend &= occupied;
    p.syncSlot = 0;
  }
  return true;
}

bool LocalList::next(Packet &out) {
  if (!toSend) return false;
  // Round robin between pending keys. Repeated edits before TX use the latest value.
  const uint32_t remaining = toSend & (UINT32_MAX << cursor);
  const unsigned slot = firstSlot(remaining ? remaining : toSend);
  cursor = (slot+1) % capacity;
  toSend &= ~(uint32_t{1} << slot);
  const auto &p = table[indices[slot]];
  out = {p.syncKey, bitsOf(p)};
  return true;
}

bool LocalList::receive(const Packet &message, Apply apply) {
  if (!message.key || !apply) return false;
  for (size_t i = 0; i < count; ++i) {
    const auto &p = table[i];
    if (p.syncKey != message.key) continue;
    double value;
    if (p.integer) {
      value = static_cast<int32_t>(message.bits);
    } else {
      if ((message.bits & 0x7f800000u) == 0x7f800000u) return false;
      float f;
      memcpy(&f, &message.bits, sizeof(f));
      value = f;
    }
    if (!validParameterValue(p, value) || !apply(i, value)) return false;
    // A remote write may have superseded an unsent local edit. Never read
    // the new CAN value back out through that old pending bit.
    if (p.syncSlot) toSend &= ~(uint32_t{1} << (p.syncSlot-1));
    return true;
  }
  return false;
}

void LocalList::masks(char *allowed, char *checked, uint32_t &names) const {
  static const char hex[] = "0123456789abcdef";
  names = 0xffffffff;
  for (size_t base = 0; base < count; base += 4) {
    unsigned a = 0, b = 0;
    for (size_t i = base; i < count && i < base+4; ++i) {
      names = X6::extend(names, table[i].name, strlen(table[i].name)+1);
      if (eligible(i)) a |= 1u << (i-base);
      if (selected(i)) b |= 1u << (i-base);
    }
    *allowed++ = hex[a];
    *checked++ = hex[b];
  }
  *allowed = *checked = 0;
  names = ~names;
}

bool Mailboxes::accept(const Packet &message) {
  SharedStateGuard guard;
  if (used == capacity) return false;
  rx[(head+used) % capacity] = message;
  ++used;
  return true;
}

bool Mailboxes::take(Packet &message) {
  SharedStateGuard guard;
  if (!used) return false;
  message = rx[head];
  head = (head+1) % capacity;
  --used;
  return true;
}

bool Mailboxes::produce() {
  if (pending || !local.next(tx)) return false;
  pending = true; // Links clears this only after copying the whole packet.
  return true;
}
} // namespace ParameterSync
#endif
