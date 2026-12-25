#pragma once
#include <stdint.h>

// Teensy's nano printf does not consume %llu. A following %s could then
// interpret an integer or an alignment word as a string pointer.
using DecimalBuffer = char[21];  // UINT64_MAX has 20 digits, plus the terminator.
inline const char *decimal64(uint64_t value, DecimalBuffer &buffer) {
  char *p = buffer + sizeof(buffer);
  *--p = '\0';
  do {
    *--p = static_cast<char>('0' + value % 10);
    value /= 10;
  } while (value);
  return p;
}
