#pragma once
#include <Wire.h>
#include <string>

constexpr int WHITE = 1, SSD1306_WHITE = 1, SSD1306_BLACK = 0, SSD1306_SWITCHCAPVCC = 2;
constexpr int SSD1306_PAGEADDR = 0x22, SSD1306_COLUMNADDR = 0x21;
inline std::string panelText;
class Adafruit_SSD1306 {
  uint8_t pixels[512]{};
public:
  Adafruit_SSD1306(int, int, PanelWire *, int) {}
  bool begin(int, int) { return true; }
  void clearDisplay() { panelText.clear(); }
  void display() {}
  uint8_t *getBuffer() { return pixels; }
  void setTextSize(int, int = 1) {}
  void setTextColor(int) {}
  void setCursor(int, int) {}
  void drawBitmap(int, int, const uint8_t *, int, int, int) {}
  void fillRect(int x, int, int, int, int) { if (!x) panelText.clear(); }
  void print(const char *text) { panelText += text; }
  void print(char c) { panelText += c; }
  void print(unsigned n) { panelText += std::to_string(n); }
  void print(int n) { panelText += std::to_string(n); }
  void print(float, int) {}
  void println(const char *text) { print(text); }
};
