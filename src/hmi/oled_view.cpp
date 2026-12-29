#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "hmi/oled_view.h"
#include "hmi/human_interface.h"
#include <Arduino.h>
#include <cstring>
#include <initializer_list>
#pragma push_macro("PROGMEM")
#include <glcdfont.c> // Same classic 5-column ASCII font as Adafruit_GFX.
#pragma pop_macro("PROGMEM")

namespace Oled {
namespace {
static_assert(SCREEN_WIDTH == 128 && SCREEN_HEIGHT == 64);
// The header is 16 px tall. The separator occupies row 17; the last device row
// stays entirely within rows 48..63 on the two-colour display.
constexpr int headerHeight = 16, ruleY = 17;
constexpr int listStart = 19, rowStep = 15, rowHeight = 14;
constexpr int cellWidth = 63, cellStep = 65, textPitch = 9;
// Row masks for the twelve characters used by the lock and confirmation panels.
constexpr uint16_t han[][12] PROGMEM = {
    {0x000, 0x7fc, 0x004, 0x004, 0x404, 0x404, 0x7fc, 0x400, 0x400, 0x402, 0x402, 0x3fe}, // 已
    {0x410, 0x692, 0x854, 0x010, 0xefe, 0x482, 0x492, 0xe92, 0x492, 0x428, 0x644, 0x582}, // 锁
    {0x080, 0x040, 0xffe, 0x802, 0x000, 0xffe, 0x040, 0x240, 0x27c, 0x240, 0x540, 0x8fe}, // 定
    {0x23e, 0x392, 0x492, 0x926, 0x7c0, 0x554, 0x7de, 0x564, 0x7c4, 0x55e, 0x544, 0x8c4}, // 解
    {0x000, 0xfc0, 0x4bc, 0x494, 0x794, 0x494, 0x794, 0x494, 0x4c8, 0xf88, 0x094, 0x0a2}, // 取
    {0x010, 0x492, 0x254, 0x010, 0x8fe, 0x482, 0x0fe, 0x082, 0x2fe, 0x482, 0x882, 0x086}, // 消
    {0x020, 0xf3c, 0x244, 0x208, 0x47e, 0x752, 0xd7e, 0x552, 0x57e, 0x752, 0x552, 0x086}, // 确
    {0x410, 0x210, 0x010, 0x010, 0xe10, 0x210, 0x228, 0x228, 0x2a8, 0x344, 0x244, 0x082}, // 认
    {0x220, 0x210, 0x2fe, 0xf00, 0x228, 0x744, 0x6aa, 0xa28, 0x228, 0x210, 0x228, 0x2c6}, // 校
    {0x050, 0x048, 0x8fe, 0x490, 0x190, 0x2fc, 0x090, 0x090, 0x2fc, 0x490, 0x890, 0x0fe}, // 准
    {0x100, 0x17e, 0x902, 0x902, 0x902, 0x93e, 0x902, 0x902, 0x902, 0x202, 0x27e, 0x402}, // 归
    {0x7fc, 0x040, 0xffe, 0xb5a, 0x040, 0x75c, 0x0a0, 0x358, 0xdf6, 0x020, 0x1c0, 0x030}, // 零
};
// A 7x11 fixed-pitch face for both device names and readings.
constexpr char letters[] PROGMEM = " #%+-./0123456789:>?ABCDEFGHIJKLMNOPQRSTUVWXYZ_imsu\xF8";
constexpr uint8_t face[][11] PROGMEM = {
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},               // space
    {18, 18, 18, 127, 18, 36, 36, 127, 36, 36, 36},  // #
    {49, 73, 74, 52, 4, 8, 16, 22, 41, 73, 70},      // %
    {0, 0, 8, 8, 8, 127, 8, 8, 8, 0, 0},             // +
    {0, 0, 0, 0, 0, 62, 0, 0, 0, 0, 0},              // -
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 24, 24},             // .
    {1, 1, 2, 2, 4, 8, 16, 32, 32, 64, 64},          // /
    {62, 65, 65, 65, 65, 65, 65, 65, 65, 65, 62},    // 0
    {8, 24, 40, 8, 8, 8, 8, 8, 8, 8, 62},            // 1
    {62, 65, 1, 1, 2, 4, 8, 16, 32, 64, 127},        // 2
    {62, 65, 1, 1, 2, 28, 2, 1, 1, 65, 62},          // 3
    {2, 6, 10, 18, 34, 66, 66, 127, 2, 2, 2},        // 4
    {127, 64, 64, 64, 124, 2, 1, 1, 1, 66, 60},      // 5
    {30, 32, 64, 64, 94, 97, 65, 65, 65, 65, 62},    // 6
    {127, 1, 2, 2, 4, 4, 8, 8, 16, 16, 16},          // 7
    {62, 65, 65, 65, 65, 62, 65, 65, 65, 65, 62},    // 8
    {62, 65, 65, 65, 65, 67, 61, 1, 1, 2, 60},       // 9
    {0, 0, 24, 24, 0, 0, 0, 24, 24, 0, 0},           // :
    {0, 32, 16, 8, 4, 2, 4, 8, 16, 32, 0},           // >
    {62, 65, 1, 1, 2, 4, 8, 8, 0, 8, 8},             // ?
    {28, 34, 65, 65, 65, 127, 65, 65, 65, 65, 65},   // A
    {126, 65, 65, 65, 65, 126, 65, 65, 65, 65, 126}, // B
    {62, 65, 64, 64, 64, 64, 64, 64, 64, 65, 62},    // C
    {124, 66, 65, 65, 65, 65, 65, 65, 65, 66, 124},  // D
    {127, 64, 64, 64, 64, 124, 64, 64, 64, 64, 127}, // E
    {127, 64, 64, 64, 64, 124, 64, 64, 64, 64, 64},  // F
    {62, 65, 64, 64, 64, 79, 65, 65, 65, 65, 62},    // G
    {65, 65, 65, 65, 65, 127, 65, 65, 65, 65, 65},   // H
    {62, 8, 8, 8, 8, 8, 8, 8, 8, 8, 62},             // I
    {31, 4, 4, 4, 4, 4, 4, 4, 68, 68, 56},           // J
    {65, 66, 68, 72, 80, 96, 80, 72, 68, 66, 65},    // K
    {64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 127},   // L
    {65, 99, 99, 85, 85, 73, 73, 65, 65, 65, 65},    // M
    {65, 65, 97, 81, 81, 73, 69, 69, 67, 65, 65},    // N
    {62, 65, 65, 65, 65, 65, 65, 65, 65, 65, 62},    // O
    {126, 65, 65, 65, 65, 126, 64, 64, 64, 64, 64},  // P
    {62, 65, 65, 65, 65, 65, 65, 73, 69, 66, 61},    // Q
    {126, 65, 65, 65, 65, 126, 72, 68, 66, 65, 65},  // R
    {62, 65, 64, 64, 32, 28, 2, 1, 1, 65, 62},       // S
    {127, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8},             // T
    {65, 65, 65, 65, 65, 65, 65, 65, 65, 65, 62},    // U
    {65, 65, 65, 65, 65, 65, 34, 34, 20, 20, 8},     // V
    {65, 65, 65, 65, 65, 73, 73, 85, 85, 99, 65},    // W
    {65, 65, 34, 34, 20, 8, 20, 34, 34, 65, 65},     // X
    {65, 65, 34, 34, 20, 8, 8, 8, 8, 8, 8},          // Y
    {127, 1, 2, 4, 4, 8, 16, 16, 32, 64, 127},       // Z
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 127},             // _
    {8, 8, 0, 0, 24, 8, 8, 8, 8, 8, 28},             // i
    {0, 0, 0, 0, 118, 73, 73, 73, 73, 73, 73},       // m
    {0, 0, 0, 0, 62, 64, 64, 62, 1, 1, 126},         // s
    {0, 0, 0, 0, 65, 65, 65, 65, 65, 67, 61},        // u
    {28, 34, 34, 28, 0, 0, 0, 0, 0, 0, 0},           // °
};
static_assert(sizeof(face) / sizeof(face[0]) + 1 == sizeof(letters));
const char *const titles[] = {"", "SD", "", "CAN", "IMU", "RC", "AIR", "GPS", "GCS"};

struct Canvas {
  uint8_t *buffer;
  void pixel(int x, int y) {
    if (unsigned(x) < SCREEN_WIDTH && unsigned(y) < SCREEN_HEIGHT)
      buffer[(y / 8) * SCREEN_WIDTH + x] ^= uint8_t(1u << (y % 8));
  }
  void invert(int x, int y, int w, int h) {
    for (int j = y; j < y + h; ++j)
      for (int i = x; i < x + w; ++i) pixel(i, j);
  }
  void text(int x, int y, const char *s) {
    for (; *s && x + 7 <= SCREEN_WIDTH; ++s, x += textPitch) {
      const auto *p = std::strchr(letters, static_cast<unsigned char>(*s));
      if (!p) p = std::strchr(letters, '?');
      const auto &rows = face[p - letters];
      for (int j = 0; j < 11; ++j)
        for (int i = 0; i < 7; ++i)
          if (rows[j] & (0x40 >> i)) pixel(x + i, y + j);
    }
  }
  void title(int x, int y, const char *s) {
    for (; *s && x + 10 <= SCREEN_WIDTH; ++s, x += 12) {
      for (int i = 0; i < 5; ++i) {
        const auto col = font[5 * static_cast<unsigned char>(*s) + i];
        for (int j = 0; j < 7; ++j)
          if (col & (1 << j)) invert(x + i * 2, y + j * 2, 2, 2);
      }
    }
  }
  void glyph(int x, int y, unsigned ch) {
    for (int j = 0; j < 12; ++j)
      for (int i = 0; i < 12; ++i)
        if (han[ch][j] & (0x800 >> i)) pixel(x + i, y + j);
  }
  void lock(bool locked, bool selected) {
    const int shackle = locked ? 70 : 73;
    invert(shackle + 1, 1, 5, 1);
    invert(shackle, 2, 1, 4);
    invert(shackle + 6, 2, 1, locked ? 4 : 2);
    invert(68, 6, 11, 8);
    invert(72, 8, 3, 2);
    invert(73, 10, 1, 2);
    glyph(85, 2, 0);
    glyph(98, 2, locked ? 1 : 3);
    glyph(111, 2, locked ? 2 : 1);
    if (!locked) invert(85, 1, 38, 14);
    if (selected) {
      for (int x : {65, 120})
        for (int y : {0, 15}) invert(x, y, 8, 1);
      for (int x : {65, 126})
        for (int y : {1, 10}) invert(x, y, 2, 5);
    }
  }
  void header(const View &v) {
    invert(0, ruleY, SCREEN_WIDTH, 1);
    lock(v.locked, v.layout == Layout::Home && v.page == Page::Lock);
    if (v.layout == Layout::Home || v.page == Page::Lock) {
      const char id[] = {v.id, 0};
      title(6, 1, id);
      text(std::strlen(v.log) == 2 ? 32 : 23, 2, v.log);
      if (v.page == Page::SD) invert(0, 0, cellWidth, headerHeight);
    } else {
      title(5, 1, titles[int(v.page)]);
    }
  }
  void home(const View &v) {
    for (int i = 0; i < 6; ++i) {
      const int x = (i % 2) * cellStep, y = listStart + (i / 2) * rowStep;
      const int page = int(Page::Can) + i;
      text(x + (page == int(Page::Radio) ? 10 : 5), y + 1, titles[page]);
      text(x + 30, y + 1, ":");
      text(x + 41, y + 1, v.fields[i]);
      if (int(v.page) == page) invert(x, y, cellWidth, rowHeight);
    }
  }
  void details(const View &v) {
    const int first = v.selected == 0 ? 0 : v.selected + 1 == v.count ? v.count - 3 : v.selected - 1;
    for (int i = 0; i < 3; ++i) {
      const int y = listStart + i * rowStep;
      const char *value = v.fields[2 * i + 1];
      const int x = 120 - textPitch * int(std::strlen(value));
      text(4, y + 1, v.fields[2 * i]);
      text(x, y + 1, value);
      if (first + i == v.selected)
        invert(0, y, 123, rowHeight);
      else if (!std::strcmp(value, "NO") || !std::strcmp(value, "ERR") || !std::strcmp(value, "PART"))
        invert(x - 2, y, 122 - x, rowHeight);
    }
    constexpr int track = SCREEN_HEIGHT - listStart - 1;
    const int thumb = track / v.count;
    const int top = listStart + ((track - thumb) * v.selected + (v.count - 1) / 2) / (v.count - 1);
    for (int y = listStart; y < listStart + track; y += 2)
      if (y < top || y >= top + thumb) pixel(126, y);
    invert(125, top, 3, thumb);
  }
  void prompt(const View &v) {
    if (v.page == Page::Lock) {
      glyph(47, 25, v.locked ? 3 : 1);
      glyph(59, 25, v.locked ? 1 : 2);
    } else {
      glyph(47, 25, v.page == Page::Imu ? 8 : 10);
      glyph(59, 25, v.page == Page::Imu ? 9 : 11);
    }
    text(74, 26, "?");
    glyph(20, 50, 4);
    glyph(32, 50, 5);
    glyph(84, 50, 6);
    glyph(96, 50, 7);
    invert(v.yes ? 72 : 8, 48, 48, 16);
  }
};
} // namespace

FLASHMEM void draw(const View &v, uint8_t *pixels) {
  std::memset(pixels, 0, SCREEN_BYTES);
  Canvas c{pixels};
  if (v.layout == Layout::Alert) {
    for (int i = 0; i < 3; ++i) {
      const int len = int(std::strlen(v.fields[i]));
      if (len <= 10)
        c.title((SCREEN_WIDTH - (12 * len - 2)) / 2, 1 + i * 24, v.fields[i]);
      else
        c.text((SCREEN_WIDTH - (textPitch * len - 2)) / 2, 2 + i * 24, v.fields[i]);
    }
    return;
  }
  c.header(v);
  switch (v.layout) {
  case Layout::Home:
    c.home(v);
    break;
  case Layout::Detail:
    c.details(v);
    break;
  case Layout::Confirm:
    c.prompt(v);
    break;
  case Layout::Failure:
    c.title(53, 34, "NO");
    break;
  case Layout::Progress:
    c.text(7, 23, v.fields[0]);
    c.invert(7, 49, 114, 12);
    c.invert(8, 50, 112, 10);
    c.invert(9, 51, 110 * v.progress / 100, 8);
    break;
  default:
    for (int i = 0; i < 3; ++i) c.text(5, listStart + 1 + i * rowStep, v.fields[i]);
  }
}
} // namespace Oled
#endif
