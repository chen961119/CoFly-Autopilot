#pragma once

#include "config/flight_config.h"
#include <Arduino.h>
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
void injectRadioFrame(const float (&channels)[8]);
void resetInjectedRadio();
#endif
void radioSetup();
// 主机 Radio 任务独占接收器并锁存八通道。
bool pollRadioInput();
// 仅在本次锁存了新的有效输入时返回 true。
bool latchRadioInput();
// Flight Mode Manager 在取得整帧映射后消费标志。多个新帧合并时使用最新的有效杆量。
bool takeNewRadioInput();
// 仅供 Parameters 在遥控标定参数改变时重算有效通道，不推进滤波。
void refreshRadioNormalization();
uint32_t radioExpiryDelayMs();

// Eight SD-backed normalization parameter groups. PWM values are in microseconds.
struct RadioChannelParameters {
  float minimum, maximum, trim, reverse, deadzone;
};
extern RadioChannelParameters radioChannelParameters[8];
extern int radio_channel1_raw, radio_channel2_raw, radio_channel3_raw, radio_channel4_raw;
extern int radio_channel5_raw, radio_channel6_raw, radio_channel7_raw, radio_channel8_raw;
extern float radio_channel1_normalized, radio_channel2_normalized, radio_channel3_normalized, radio_channel4_normalized;
extern float radio_channel5_normalized, radio_channel6_normalized, radio_channel7_normalized, radio_channel8_normalized;
// A lost-frame flag alone does not invalidate otherwise usable SBUS channels.
bool radioInputValid();
// Read-only diagnostics for the display, independent of flight mode selection.
enum class RadioInputStatus : uint8_t { Missing, Timeout, Failsafe, Invalid, Valid };
RadioInputStatus radioInputStatus();
bool readTuningChannel(unsigned channel, float &normalized);
// Complete SBUS frames with bit 0x04 set since boot, including combined flags.
uint32_t sbusLostFrameCount();
