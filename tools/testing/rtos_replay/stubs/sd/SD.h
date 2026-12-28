#pragma once
#include <Arduino.h>

constexpr int FILE_READ = 0;
struct DateTimeFields { unsigned year, mon, mday, hour, min, sec; };

struct File {
  enum Kind { Closed, Root, Folder, Data } kind = Closed;
  unsigned index = 0;
  uint64_t length = 0;
  size_t pos = 0;

  explicit operator bool() const { return kind != Closed; }
  void close() { kind = Closed; }
  bool isDirectory() const { return kind == Root || kind == Folder; }
  File openNextFile(int) {
    assert(kind == Root);
    if (++index == 1) return {Data, 0, length};
    if (index == 2) return {Folder};
    return {};
  }
  const char *name() const { return kind == Data ? "a" : "b"; }
  uint64_t size() const { return length; }
  bool getModifyTime(DateTimeFields &tm) const {
    tm = {126, 0, 1, 0, 0, 0};
    return kind == Data;
  }
  bool seek(uint64_t offset) {
    if (offset > 3) return false;
    pos = static_cast<size_t>(offset);
    return true;
  }
  size_t read(uint8_t *dst, size_t n) {
    assert(kind == Data && pos + n <= 3);
    memcpy(dst, "abc" + pos, n);
    pos += n;
    return n;
  }
};

inline struct MockSD {
  uint64_t length = 3;
  File open(const char *path, int) {
    if (!strcmp(path, "/")) return {File::Root, 0, length};
    if (!strcmp(path, "/a")) return {File::Data, 0, length};
    return {};
  }
} SD;
