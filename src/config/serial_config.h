#pragma once

#include <Arduino.h>

// 第一 USB CDC 在普通、调试固件中始终保留给地面站与常规输出。
#define USBSerial Serial
#define SbusSerial Serial1    // 5GTR1，RX1 = D0
// #define SbusSerial Serial2 // 原 H1 第 6 路信号，RX2 = D7
#define TelemetrySerial Serial8
#define GpsSerial Serial7     // 5GTR7，RX7 = D28，TX7 = D29
// X6 / LR900 透明串口，8N1，无硬件流控。高速双工、自动频点时单向约 2100 B/s。
constexpr unsigned long TELEMETRY_BAUD = 115200;

namespace BoardPins {
constexpr unsigned imuButton = 41, modeButton = 36;    // 新板 HAPS50-CAN，D31 接 CAN TX
// constexpr unsigned imuButton = 31, modeButton = 36; // 旧板 HAPS50-3imuindi
constexpr unsigned menuLeft = imuButton, menuRight = modeButton; // SW1 选择/返回，SW3 确认
}



// 其余串口按用途分配。5GTR6 的 D24/D25 已用于空速计 Wire2。
#if defined(COFLY_TEENSY_DEBUG)
#if !defined(USB_DUAL_SERIAL) || defined(USB_SERIAL)
#error "CoFly debug requires USB_DUAL_SERIAL without USB_SERIAL"
#endif
// 调试暂停时部分后台刷新不再执行；查询输入前主动提交 GDB 响应。
class GdbUsbSerial : public Stream {
public:
  void begin(unsigned long baud) { SerialUSB1.begin(baud); }
  int available() override { SerialUSB1.send_now(); return SerialUSB1.available(); }
  int availableForWrite() override { return SerialUSB1.availableForWrite(); }
  int read() override { return SerialUSB1.read(); }
  int peek() override { return SerialUSB1.peek(); }
  void flush() override { SerialUSB1.send_now(); }
  size_t write(uint8_t value) override { return SerialUSB1.write(value); }
  size_t write(const uint8_t *data, size_t size) override { return SerialUSB1.write(data, size); }
  explicit operator bool() const { return static_cast<bool>(SerialUSB1); }
};
inline GdbUsbSerial gdbUsbSerial;
#define DebugSerial gdbUsbSerial
#endif
