#include "math/units.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "interface/human_interface.h"
#include "allocation/control_allocation.h"
#include "system/flight_clock.h"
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
// 按键相关
const int DEBOUNCE_DELAY = 10;              // 消抖时间(ms)
const unsigned long SHORT_PRESS_TIME = 50;  // 短按时间(ms)
const unsigned long LONG_PRESS_TIME = 1000; // 长按时间(ms)
bool buttonActive = false;
bool longPressActive = false;
unsigned long buttonPressTime = 0;

bool buttonActive1 = false; // 第二个按键
bool longPressActive1 = false;
unsigned long buttonPressTime1 = 0;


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

unsigned long blink_counter, blink_delay;
bool blinkAlternate;

} // namespace

// 根据当前飞行模式设置 32、33 号模式指示灯电平。
void displayFlightModeIndicators(FlightMode mode) {
  if (mode == STABILIZE_MODE) {
    digitalWrite(33, HIGH);
    digitalWrite(32, HIGH);
  } else if (mode == MANUAL_MODE) {
    digitalWrite(33, HIGH);
    digitalWrite(32, LOW);
  }
}

// 启动 USB 调试串口。
void beginHumanInterfaceLinks() {
  USBSerial.begin(500000);
}

// 初始化按键和 OLED。
void initializeHumanInterface() {
  pinMode(32, OUTPUT);
  pinMode(33, OUTPUT);
  pinMode(36, OUTPUT);
  pinMode(36, INPUT_PULLUP);
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    USBSerial.println(F("SSD1306 allocation failed"));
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

// 按当前闪烁间隔更新板载 LED，供观察主循环是否仍在运行。
void loopBlink() {
  // 以长短交替的节奏闪烁板载 LED，表示主循环仍在运行。
  if (current_time - blink_counter > blink_delay) {
    blink_counter = micros();
    digitalWrite(13, blinkAlternate); // 13 号引脚连接板载 LED。

    if (blinkAlternate == 1) {
      blinkAlternate = 0;
      blink_delay = 100000;
    } else if (blinkAlternate == 0) {
      blinkAlternate = 1;
      blink_delay = 2000000;
    }
  }
}

// 按指定次数闪烁板载 LED；upTime、downTime 单位为 ms。
void setupBlink(int numBlinks, int upTime, int downTime) {
  // 初始化阶段按指定次数和亮灭时间闪烁；时间单位为 ms。
  for (int j = 1; j <= numBlinks; j++) {
    digitalWrite(13, LOW);
    delay(downTime);
    digitalWrite(13, HIGH);
    delay(upTime);
  }
}


//=========================================================================================//

// 显示和打包辅助函数。

// 把传入的机体编号文字绘制到 OLED 指定位置并立即刷新。
void displayID(char *ss) {
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  // display.clearDisplay();
  display.setTextSize(2, 2);           // 使用双倍字体。
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.setCursor(100, 12);          // 指定文本起点。
  display.println(ss);                 // 直接用指针的形式。
  display.display();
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
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  drawLoggerStatus(loggerStatus());
  display.display();
}

// 按显示频率刷新相对转角及姿态角；关闭显示时直接返回。
void displayRebootRequired() {
  static bool shown = false;
  if (shown) return;
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(28, 0);
  display.print("REBOOT");
  display.setCursor(16, 16);
  display.print("REQUIRED");
  display.display();
  shown = true;
}

void displayAttitude() {
  if (parameterRebootRequired()) { displayRebootRequired(); return; }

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
  if (!aircraftConfigurationValid()) {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("SET ID / COUNT");
    display.setCursor(0, 8);
    display.print("USB CONFIG");
    display.display();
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
    display.display();
    return;
  }

  // 第一行：MT6701 减去零点后的相对角。
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 0, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 0);
  display.print("Relat: ");
  if (rotateSensorValid()) {
    display.print(Units::toDegrees(relativeAngle_ready), 1);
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
  display.print(Units::toDegrees(att[0]), 1);
  display.print((char)247); // 度符号°

  // 第三行：俯仰角
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 16, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 16);
  display.print("Pitch:");
  display.print(Units::toDegrees(att[1]), 1);
  display.print((char)247);

  // 第四行：偏航角速度
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE); // 白色文字。
  display.fillRect(30, 24, 50, 8, SSD1306_BLACK);
  display.setCursor(0, 24);
  display.print("Yaw:  ");
  display.print(Units::toDegrees(att[2]), 1);
  display.print((char)247);

  // 图形化指示（简易人工地平仪）
  // drawArtificialHorizon(roll, pitch);

  display.display();
}

// 显示启动位图，等待 1 秒后清空 OLED 缓冲区。
void displaythumbsup() {
  if (parameterRebootRequired()) { displayRebootRequired(); return; }
  display.drawBitmap(0,       // 居中X位置
                     0,       // 居中Y位置
                     logo,    // 位图数据
                     128, 32, // 宽度和高度
                     WHITE    // 颜色
  );

  // 显示绘制的内容
  display.display();

  delay(1000);
  display.clearDisplay();
}

// 处理 36、31 号按键：短按转角清零，长按切换锁定/显示或触发 IMU 标定。
// 使用 millis() 判断按压时长，触发校准时会阻塞主循环。
void ProcessButtonState() {

  int buttonState = digitalRead(36);
  int buttonState1 = digitalRead(31);

  // 2. 检测按键按下（下降沿）
  if (buttonState == LOW && !buttonActive) {
    buttonActive = true;
    buttonPressTime = millis();
    delay(DEBOUNCE_DELAY); // 消抖延迟
    USBSerial.println("按键按下");
  }

  // 3. 检测按键释放（上升沿）
  if (buttonState == HIGH && buttonActive) {
    buttonActive = false;

    // 判断是短按还是长按释放
    if (millis() - buttonPressTime < LONG_PRESS_TIME) {
      if (millis() - buttonPressTime >= SHORT_PRESS_TIME) {
        if (!sensorCalibrationBusy()) ResetRotateSensor();
      }
      // 如果短于SHORT_PRESS_TIME，不视为有效短按
    }
    USBSerial.println("按键释放");
  }

  // 4. 检测长按（持续按下）
  if (buttonActive && !longPressActive &&
      (millis() - buttonPressTime >= LONG_PRESS_TIME)) {
    longPressActive = true;
    USBSerial.println("长按一次");
    setFlightLocked(!isFlightLocked());
    if (isFlightLocked()) commandSafeActuatorPositions();
  }

  // 5. 重置长按状态
  if (buttonState == HIGH && longPressActive) {
    longPressActive = false;
  }

  // 第二个按键

  // 2. 检测按键按下（下降沿）
  if (buttonState1 == LOW && !buttonActive1) {
    buttonActive1 = true;
    buttonPressTime1 = millis();
    delay(DEBOUNCE_DELAY); // 消抖延迟
    USBSerial.println("按键2按下");
  }

  // 3. 检测按键释放（上升沿）
  if (buttonState1 == HIGH && buttonActive1) {
    buttonActive1 = false;
    USBSerial.println("按键2释放");
  }

  // 4. 检测长按（持续按下）
  if (buttonActive1 && !longPressActive1 &&
      (millis() - buttonPressTime1 >= LONG_PRESS_TIME)) {
    longPressActive1 = true;
    // USBSerial.println("长按一次");
    //  第一行：相对滚转角
    USBSerial.println("3s后开始校准IMU");
    // delay(500);
    USBSerial.println("2s开始校准IMU");
    // delay(500);
    USBSerial.println("1s开始校准IMU");
    // delay(500);
    // 标定会阻塞主循环；先锁定并立即写出安装中位。
    setFlightLocked(true);
    commandSafeActuatorPositions();
    if (!sensorCalibrationBusy()) calculate_IMU_error();
    USBSerial.println("校准IMU完成");
    // delay(500);
  }

  // 5. 重置长按状态
  if (buttonState1 == HIGH && longPressActive1) {
    longPressActive1 = false;
  }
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
