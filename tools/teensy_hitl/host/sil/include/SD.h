#pragma once
constexpr int BUILTIN_SDCARD=0;
struct SilStorage {bool begin(int){return false;}};
inline SilStorage SD;
