#pragma once
#include <Wire.h>
#include <string>

constexpr int WHITE = 1, SSD1306_WHITE = 1, SSD1306_BLACK = 0, SSD1306_SWITCHCAPVCC = 2;
constexpr int SSD1306_PAGEADDR = 0x22, SSD1306_COLUMNADDR = 0x21;
constexpr int SSD1306_SEGREMAP = 0xA0, SSD1306_COMSCANINC = 0xC0;
inline bool columnsReversed, rowsReversed;
inline std::string panelText;
class Adafruit_SSD1306 {
  uint8_t pixels[1024]{};

public:
  Adafruit_SSD1306(int w, int h, PanelWire *, int) { assert(w == 128 && h == 64); }
  bool begin(int, int addr) {
    assert(addr == 0x3C);
    columnsReversed = rowsReversed = false;
    return true;
  }
  void ssd1306_command(uint8_t cmd) {
    if (cmd == 0xA0)
      columnsReversed = true;
    else if (cmd == 0xC0)
      rowsReversed = true;
    else
      assert(false);
  }
  void clearDisplay() {
    panelText.clear();
    memset(pixels, 0, sizeof(pixels));
  }
  void display() {
    assert(columnsReversed && rowsReversed);
    memcpy(Wire1.screen, pixels, sizeof(pixels));
  }
  uint8_t *getBuffer() { return pixels; }
  void setTextSize(int, int = 1) {}
  void setTextColor(int) {}
  void setCursor(int, int) {}
  void drawBitmap(int x, int y, const uint8_t *bitmap, int w, int h, int color) {
    assert(x >= 0 && y >= 0 && x + w <= 128 && y + h <= 64 && color == SSD1306_WHITE);
    for (int j = 0; j < h; ++j)
      for (int i = 0; i < w; ++i)
        if (bitmap[j * ((w + 7) / 8) + i / 8] & (0x80u >> (i % 8)))
          pixels[((y + j) / 8) * 128 + x + i] |= uint8_t(1u << ((y + j) % 8));
  }
  void fillRect(int x, int, int, int, int) {
    if (!x) panelText.clear();
  }
  void print(const char *text) { panelText += text; }
  void print(char c) { panelText += c; }
  void print(unsigned n) { panelText += std::to_string(n); }
  void print(int n) { panelText += std::to_string(n); }
  void print(float, int) {}
  void println(const char *text) { print(text); }
  void println(int n) { print(n); }
};
