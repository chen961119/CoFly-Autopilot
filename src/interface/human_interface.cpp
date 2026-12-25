#include "math/units.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "interface/human_interface.h"
#include "system/rtos_sync.h"
#include <Adafruit_SSD1306.h>
#include "logging/logger.h"
#include <Wire.h>
#include "interaircraft_comm/interaircraft_comm.h"
#include "sensors/sensor_processing.h"
#include "sensors/sensor_calibration.h"
#include "system/flight_lock.h"
#include "actuators/actuator_output.h"
#include "parameters/parameter_service.h"

namespace {
// HAPS50-CAN：SW1/BTN4 接 U20.16，SW3/BTN3 接 U20.21。D31 是 CTX3。
constexpr unsigned calibrationPin = 41, modePin = 36;
constexpr unsigned led1Pin = 33, led2Pin = 32; // 两灯均由低电平点亮。
bool led2On = false; // 仅由 HMI 任务读写。
const int DEBOUNCE_DELAY = 10;              // 消抖时间(ms)
const unsigned long SHORT_PRESS_TIME = 50;  // 短按时间(ms)
const unsigned long LONG_PRESS_TIME = 1000; // 长按时间(ms)
struct Button {
  bool raw = false, down = false, longPress = false;
  uint32_t rawChanged = 0, pressedAt = 0;
};
Button modeButton, calibrationButton;
struct {
  bool visible = false;
  const char *rejection = nullptr;
  uint32_t lastRunningMs = 0;
} calibrationNotice;
bool displayReady = false, slicedRefresh = false;
constexpr unsigned displayBytes = SCREEN_WIDTH * SCREEN_HEIGHT / 8;
unsigned displayOffset = displayBytes;

// OLED 显示器状态与初始化参数。
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, OLED_RESET);


// 特殊图案
const unsigned char logo[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xf0, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f,
    0xfe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x1f, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xff, 0x80, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3f,
    0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xff, 0xff, 0x80, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xff,
    0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x7f, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x01, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f, 0xff, 0x81, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f,
    0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xc0, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f,
    0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xfe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f,
    0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xf8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f,
    0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf0, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf0,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 0x81, 0xff, 0xff,
    0xff, 0xff, 0xff, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0f,
    0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x03, 0xff, 0x81, 0xff, 0xff, 0xff, 0xff, 0xf8, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};


unsigned long lastdispTime = 0;
unsigned int displayfreq = 10; // 显示屏帧率。

void refreshDisplay() {
  if (!displayReady) return;
  if (slicedRefresh) displayOffset = 0;
  else display.display();
}
} // namespace

void initializeFlightModeIndicators() {
  pinMode(led1Pin, OUTPUT);
  digitalWrite(led1Pin, HIGH);
  pinMode(led2Pin, OUTPUT);
  digitalWrite(led2Pin, HIGH);
  led2On = false;
}

// 手动亮 LED2，增稳两灯均灭。只有灯态变化时才写 GPIO。
void displayFlightModeIndicators(FlightMode mode) {
  const bool manual = mode == MANUAL_MODE;
  if (manual == led2On) return;
  digitalWrite(led2Pin, manual ? LOW : HIGH);
  led2On = manual;
}

// 初始化按键和 OLED。
void initializeHumanInterface() {
  pinMode(modePin, INPUT_PULLUP);
  pinMode(calibrationPin, INPUT_PULLUP);
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS);
  if (!displayReady) {
    USBSerial.println(F("SSD1306 allocation failed"));
    return;
  }
  display.clearDisplay();
  displaythumbsup();

}

// 按编译配置在 OLED 上显示本机 A～G 编号。
void displayAircraftIdentity() {
if ((aircraftId() == 1)) {
  displayID("A");
} else if ((aircraftId() == 2)) {
  displayID("B");
} else if ((aircraftId() == 3)) {
  displayID("C");
} else if ((aircraftId() == 4)) {
  displayID("D");
} else if ((aircraftId() == 5)) {
  displayID("E");
} else if ((aircraftId() == 6)) {
  displayID("F");
} else if ((aircraftId() == 7)) {
  displayID("G");
} else {
  displayID("?");
}
  if (!imuCalibrationValid()) displayAttitude();
}

// 把传入的机体编号文字绘制到 OLED 指定位置并立即刷新。
void displayID(const char *ss) {
  if (!displayReady) return;
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  // display.clearDisplay();
  display.setTextSize(2, 2);           // 使用双倍字体。
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.setCursor(100, 12);          // 指定文本起点。
  display.println(ss);                 // 直接用指针的形式。
  refreshDisplay();
}

// 表头通过读回校验后才显示编号。右侧下方留给机号。
static void drawLoggerStatus(LoggerStatus status) {
  display.fillRect(100, 0, 28, 8, SSD1306_BLACK);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(100, 0);
  switch (status) {
    case LoggerStatus::NoCard:    display.print("MISS"); break;
    case LoggerStatus::Checking:  display.print("CHK"); break;
    case LoggerStatus::Paused:    display.print("PAUS"); break;
    case LoggerStatus::Error:     display.print("ERR"); break;
    case LoggerStatus::Recording: display.print(loggerFileNumber()); break;
  }
}

void displayfilenum() {
  if (!displayReady) return;
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  drawLoggerStatus(loggerStatus());
  refreshDisplay();
}

// 按显示频率刷新相对转角及姿态角；关闭显示时直接返回。
void displayRebootRequired() {
  if (!displayReady) return;
  static bool shown = false;
  if (shown) return;
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(28, 0);
  display.print("REBOOT");
  display.setCursor(16, 16);
  display.print("REQUIRED");
  refreshDisplay();
  shown = true;
}

// 只覆盖左侧 16 列，保留右侧日志状态和机号。按键作业结束后再显示约 4 秒。
static bool drawButtonCalibration() {
  if (!calibrationNotice.visible) return false;
  const auto state = sensorCalibrationSnapshot();
  const auto now = millis();
  const char *rejection = calibrationNotice.rejection;
  const bool running = !rejection && state.fromButton && !strcmp(state.status, "RUNNING");
  if (running) calibrationNotice.lastRunningMs = now;
  if ((!rejection && !state.fromButton) || now - calibrationNotice.lastRunningMs >= 4000u) {
    calibrationNotice.visible = false;
    return false;
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  if (rejection || !strcmp(state.status, "FAILED")) {
    display.print(rejection ? "IMU CAL REJECTED" : "IMU CAL FAILED");
    display.setCursor(0, 12);
    display.print(rejection ? rejection : state.error);
  } else if (running) {
    display.print("IMU CAL ");
    display.print(int(state.progress));
    display.print('%');
    display.setCursor(0, 12);
    display.print("Keep flat/still");
  } else {
    display.print("IMU APPLIED");
    display.setCursor(0, 12);
    display.print(!strcmp(state.storage, "SAVED") ? "SAVED" : "SAVE PENDING");
  }
  return true;
}

void displayAttitude() {
  if (!displayReady) return;
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  // Finish the current frame even when slow I2C transactions extend past 100 ms.
  if (slicedRefresh && displayOffset < displayBytes) return;

  static LoggerStatus lastStatus = LoggerStatus::NoCard;
  const LoggerStatus status = loggerStatus();
  if (!isFlightLocked()) {
    // 解锁后仅在状态变化时刷新一次。
    if (status != lastStatus) {
      displayfilenum();
      lastStatus = status;
    }
    return;
  }
  float invFreq = 1.0 / displayfreq * 1000000.0;
  unsigned long checker = micros();

  if (checker - lastdispTime < invFreq)
    return;
  lastdispTime = checker;

  drawLoggerStatus(status);
  lastStatus = status;
  display.fillRect(0, 0, 96, 32, SSD1306_BLACK);
  if (drawButtonCalibration()) {
    refreshDisplay();
    return;
  }
  if (!aircraftConfigurationValid()) {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("SET ID / COUNT");
    display.setCursor(0, 8);
    display.print("USB CONFIG");
    refreshDisplay();
    return;
  }
  if (!imuCalibrationValid()) {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("IMU CAL");
    display.setCursor(0, 8);
    display.print("REQUIRED");
    display.setCursor(0, 16);
    display.print("Keep flat/still");
    refreshDisplay();
    return;
  }

  float attitude[3], relative;
  bool angleOk;
  {
    TaskCriticalSection guard;
    memcpy(attitude, att, sizeof(attitude));
    relative = relativeAngle_ready;
    angleOk = rotateSensorValid();
  }
  // 第一行：MT6701 减去零点后的相对角。
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 0, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 0);
  display.print("Relat: ");
  if (angleOk) {
    display.print(Units::toDegrees(relative), 1);
    display.print((char)247); // 度符号°
  } else {
    display.print("--");
  }

  // 第二行：滚转角
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 8, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 8);
  display.print("Roll: ");
  display.print(Units::toDegrees(attitude[0]), 1);
  display.print((char)247); // 度符号°

  // 第三行：俯仰角
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 16, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 16);
  display.print("Pitch:");
  display.print(Units::toDegrees(attitude[1]), 1);
  display.print((char)247);

  // 第四行：偏航角速度
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 24, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 24);
  display.print("Yaw:  ");
  display.print(Units::toDegrees(attitude[2]), 1);
  display.print((char)247);

  // 图形化指示（简易人工地平仪）
  // drawArtificialHorizon(roll, pitch);

  refreshDisplay();
}

// 显示启动位图，等待 1 秒后清空 OLED 缓冲区。
void displaythumbsup() {
  if (!displayReady) return;
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  display.drawBitmap(0,       // 居中X位置
                     0,       // 居中Y位置
                     logo,    // 位图数据
                     128, 32, // 宽度和高度
                     WHITE    // 颜色
  );

  // 显示绘制的内容
  refreshDisplay();

  // delay(1000);
  display.clearDisplay();
}

// The MT6701 and OLED are both on Wire1. Send at most 16 data bytes between
// sensor polls. A new frame starts with an explicit SSD1306 address window.
void serviceDisplayTransfer() {
  slicedRefresh = true;
  if (!displayReady || displayOffset >= displayBytes) return;
  Wire1.setClock(400000);
  if (displayOffset == 0) {
    const uint8_t window[] = {0, SSD1306_PAGEADDR, 0, SCREEN_HEIGHT / 8 - 1,
                              SSD1306_COLUMNADDR, 0, SCREEN_WIDTH - 1};
    Wire1.beginTransmission(SCREEN_ADDRESS);
    Wire1.write(window, sizeof(window));
    if (Wire1.endTransmission() != 0) displayOffset = displayBytes;
  }
  if (displayOffset < displayBytes) {
    constexpr unsigned chunk = 16;
    Wire1.beginTransmission(SCREEN_ADDRESS);
    Wire1.write(static_cast<uint8_t>(0x40));
    Wire1.write(display.getBuffer() + displayOffset, chunk);
    displayOffset = Wire1.endTransmission() == 0 ? displayOffset + chunk : displayBytes;
  }
  Wire1.setClock(100000);
}

namespace {
void pollButton(Button &button, unsigned pin, bool isModeButton) {
  const uint32_t now = millis();
  const bool raw = digitalRead(pin) == LOW;
  if (button.raw != raw) {
    button.raw = raw;
    button.rawChanged = now;
  }
  if (button.down != raw && now - button.rawChanged >= DEBOUNCE_DELAY) {
    button.down = raw;
    if (raw) {
      const char *message = isModeButton ? "按键按下\n" : "按键2按下\n";
      queueUsbDiagnosticOutput(message, strlen(message));
      button.pressedAt = button.rawChanged;
      button.longPress = false;
    } else {
      const char *message = isModeButton ? "按键释放\n" : "按键2释放\n";
      queueUsbDiagnosticOutput(message, strlen(message));
      if (isModeButton && !button.longPress && button.rawChanged - button.pressedAt >= SHORT_PRESS_TIME)
        startSensorCalibration("ROTATE");
    }
  }
  if (button.down && raw && !button.longPress && now - button.pressedAt >= LONG_PRESS_TIME) {
    button.longPress = true;
    if (isModeButton) {
      constexpr char message[] = "长按一次\n";
      queueUsbDiagnosticOutput(message, sizeof(message) - 1);
      setFlightLocked(!isFlightLocked());
    } else {
      calibrationNotice = {true, requestButtonImuCalibration(), now};
    }
  }
}
}

void ProcessButtonState() {
  pollButton(modeButton, modePin, true);
  pollButton(calibrationButton, calibrationPin, false);
}

#if COFLY_BUILD_HIL
namespace { bool hilOledReady = false; }
FLASHMEM void initializeHilIdentityDisplay() {
  hilOledReady = display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS);
  if (!hilOledReady) USBSerial.println("[HIL] OLED unavailable; USB diagnostics remain available.");
}
FLASHMEM void displayHilIdentity(bool running, bool rebootRequired) {
  if (!hilOledReady) return;
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0); display.print("HIL-"); display.print(aircraftCount()); display.println(" LOCKSTEP");
  display.print(aircraftName()); display.print(" ID:"); display.println(aircraftId());
  // 物理输出始终禁用；运行时虚拟锁定由PC控制，固定画面不冒充动态状态。
  display.println(running ? "PHYS:LOCK V:PC" : "PHYS:LOCK V:LOCK");
  display.println(rebootRequired ? "REBOOT REQUIRED" : (running ? "RUN / SCREEN FROZEN" : "CONFIG / IDLE"));
  display.display();
}
#endif
