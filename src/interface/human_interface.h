#pragma once

#include "config/flight_config.h"

// OLED 屏幕参数和人机接口函数；按键与显示状态均由实现文件维护。
constexpr int SCREEN_WIDTH = 128;
constexpr int SCREEN_HEIGHT = 32;
constexpr int OLED_RESET = -1;
constexpr int SCREEN_ADDRESS = 0x3C;

void beginHumanInterfaceLinks();
void initializeHumanInterface();
void displayAircraftIdentity();
void ProcessButtonState();
void serviceDisplayTransfer();
void loopBlink();
void setupBlink(int numBlinks, int upTime, int downTime);
void displaythumbsup();
void displayID(char *ss);
void displayfilenum();
void displayAttitude();
void displayRebootRequired();
void displayFlightModeIndicators(FlightMode mode);

// [HIL CFG 2026-10-28 v2.0] 上电初始化一次；仅配置/运行边界刷新，运行拍内禁止调用。
#if COFLY_BUILD_HIL
void initializeHilIdentityDisplay();
void displayHilIdentity(bool running, bool rebootRequired);
#endif
