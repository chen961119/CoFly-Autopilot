#include "config/serial_config.h"
// 遥控接收模块：支持编译配置选定的 PPM、PWM 或 SBUS 接收机。
// 原始实现来自 Nicholas Rehm 的 dRehmFlight 项目，后续按本项目硬件接线调整。
#include <Arduino.h>
#include "radio/radio_comm.h"
#include "system/frame_rx.h"
#include "tasks/shared_state.h"
#if COFLY_BUILD_HIL
#include "hil/hil_clock.h"
#endif
#if !defined(COFLY_BUILD_SIL)
#include <SBUS.h>  // SBUS 接收机驱动。
#if defined USE_PPM_RX || defined USE_PWM_RX
#include <util/atomic.h>
#endif
#include <atomic>
// 以下引脚用于 PWM 接收机；SBUS 实际使用 SbusSerial。
const int ch1Pin = 15; // 通道 1：滚转
const int ch2Pin = 16; // 通道 2：俯仰
const int ch3Pin = 17; // 通道 3：油门
const int ch4Pin = 20; // 通道 4：偏航
const int ch5Pin = 21; // 通道 5：油门切断
const int ch6Pin = 22; // 通道 6：辅助功能
const int PPM_Pin = 23;

#endif
namespace {
uint32_t radioTimeUs() {
#if COFLY_BUILD_HIL
  return Hil::communicationUs();
#else
  return micros();
#endif
}
struct ReceiverFrame {
  int channels[8]{};
  uint32_t receivedAt[4]{};
  bool received[4]{};
  bool failsafe = false;
  uint32_t sequence = 0;
};
ReceiverFrame pendingRadio, controlRadio;
bool newRadioInput = false;
constexpr uint32_t radioTimeoutUs = 250000u;

bool validRadioFrame(const ReceiverFrame &frame, uint32_t now) {
  if (frame.failsafe) return false;
  for (unsigned i = 0; i < 4; ++i) {
    if (!frame.received[i] || now - frame.receivedAt[i] > radioTimeoutUs ||
        frame.channels[i] < 800 || frame.channels[i] > 2200) return false;
  }
  return true;
}
#if !defined(COFLY_BUILD_SIL)
#if defined USE_PPM_RX || defined USE_PWM_RX
unsigned long rising_edge_start_1, rising_edge_start_2, rising_edge_start_3, rising_edge_start_4, rising_edge_start_5, rising_edge_start_6;
volatile unsigned long channel_1_raw, channel_2_raw, channel_3_raw, channel_4_raw, channel_5_raw, channel_6_raw;
int ppm_counter = 0;
unsigned long time_ms = 0;
volatile uint32_t radioReceivedAt[6];
volatile bool radioReceived[6];
void markRadioReceived(unsigned channel) {
  radioReceivedAt[channel] = micros();
  radioReceived[channel] = true;
}
void getPPM();
void getCh1();
void getCh2();
void getCh3();
void getCh4();
void getCh5();
void getCh6();
#elif defined USE_SBUS_RX
SBUS sbus(SbusSerial);
#endif
#endif
} // namespace

uint32_t sbusLostFrameCount() {
#if defined(USE_SBUS_RX) && !COFLY_BUILD_HIL
  return FrameRx::lostFrames();
#else
  return 0;
#endif
}

uint32_t radioExpiryDelayMs() {
  if (!controlRadio.received[0]) return UINT32_MAX;
  const uint32_t elapsed = radioTimeUs() - controlRadio.receivedAt[0];
  return elapsed > radioTimeoutUs ? 0u : (radioTimeoutUs - elapsed) / 1000u + 1u;
}

bool radioInputValid() {
  return validRadioFrame(controlRadio, radioTimeUs());
}

RadioInputStatus radioInputStatus() {
  const auto now = radioTimeUs();
  if (validRadioFrame(controlRadio, now)) return RadioInputStatus::Valid;
  if (!controlRadio.sequence) return RadioInputStatus::Missing;
  bool receiving = false;
  for (unsigned i = 0; i < 4; ++i)
    if (now - controlRadio.receivedAt[i] <= radioTimeoutUs) receiving = true;
  if (!receiving) return RadioInputStatus::Timeout;
  return controlRadio.failsafe ? RadioInputStatus::Failsafe : RadioInputStatus::Invalid;
}

// 按编译配置初始化 PPM、PWM 或 SBUS 接收机及相应中断。
#if !defined(COFLY_BUILD_SIL)
void radioSetup() {
  // PPM：单引脚中断，按相邻上升沿的间隔分离各通道。
  #if defined USE_PPM_RX
    // 配置中断输入引脚。
    pinMode(PPM_Pin, INPUT_PULLUP);
    delay(20);
    // 每次边沿变化由中断服务函数解析。
    attachInterrupt(digitalPinToInterrupt(PPM_Pin), getPPM, CHANGE);

  // PWM：每个通道分别测量高电平脉宽。
  #elif defined USE_PWM_RX
    // 配置各通道输入引脚。
    pinMode(ch1Pin, INPUT_PULLUP);
    pinMode(ch2Pin, INPUT_PULLUP);
    pinMode(ch3Pin, INPUT_PULLUP);
    pinMode(ch4Pin, INPUT_PULLUP);
    pinMode(ch5Pin, INPUT_PULLUP);
    pinMode(ch6Pin, INPUT_PULLUP);
    delay(20);
    // 为每个通道绑定边沿中断。
    attachInterrupt(digitalPinToInterrupt(ch1Pin), getCh1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ch2Pin), getCh2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ch3Pin), getCh3, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ch4Pin), getCh4, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ch5Pin), getCh5, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ch6Pin), getCh6, CHANGE);
    delay(20);

  // SBUS 接收机。
  #elif defined USE_SBUS_RX
    sbus.begin();

  #else
    // 未配置接收机类型时不执行初始化。
  #endif
}

#endif
// Names retain the original PWM-equivalent values and existing filtering.
int radio_channel1_raw, radio_channel2_raw, radio_channel3_raw, radio_channel4_raw;
int radio_channel5_raw, radio_channel6_raw, radio_channel7_raw, radio_channel8_raw;
float radio_channel1_normalized, radio_channel2_normalized, radio_channel3_normalized, radio_channel4_normalized;
float radio_channel5_normalized, radio_channel6_normalized, radio_channel7_normalized, radio_channel8_normalized;
RadioChannelParameters radioChannelParameters[8] = {
    {1000, 2000, 1500, 1, 10}, {1000, 2000, 1500, 1, 10},
    {1000, 2000, 1500, 1, 10}, {1000, 2000, 1500, 1, 10},
    {1000, 2000, 1500, 1, 10}, {1000, 2000, 1500, 1, 10},
    {1000, 2000, 1500, 1, 10}, {1000, 2000, 1500, 1, 10}};

static float normalizeRadioChannel(int raw, const RadioChannelParameters &p) {
  const float delta = raw - p.trim;
  float value = 0;
  if (delta > p.deadzone) {
    const float span = p.maximum - p.trim - p.deadzone;
    if (span > 0) value = (delta - p.deadzone) / span;
  } else if (delta < -p.deadzone) {
    const float span = p.trim - p.minimum - p.deadzone;
    if (span > 0) value = (delta + p.deadzone) / span;
  }
  return constrain(value * p.reverse, -1.0f, 1.0f);
}

bool readTuningChannel(unsigned channel, float &normalized) {
  SharedStateGuard guard;
  if (channel < 5 || channel > 8 || !radioInputValid()) return false;
#if !defined USE_SBUS_RX
  if (channel > 6 || !radioReceived[channel - 1] ||
      micros() - radioReceivedAt[channel - 1] > 250000u) return false;
#endif
  const int values[] = {radio_channel5_raw, radio_channel6_raw, radio_channel7_raw, radio_channel8_raw};
  const int raw = values[channel - 5];
  const auto &p = radioChannelParameters[channel - 1];
  if (raw < 800 || raw > 2200 || p.trim - p.deadzone <= p.minimum ||
      p.trim + p.deadzone >= p.maximum) return false;
  const float inputs[] = {radio_channel5_normalized, radio_channel6_normalized,
                          radio_channel7_normalized, radio_channel8_normalized};
  normalized = inputs[channel - 5];
  return true;
}

static void updateRadioNormalized() {
  radio_channel1_normalized = normalizeRadioChannel(radio_channel1_raw, radioChannelParameters[0]);
  radio_channel2_normalized = normalizeRadioChannel(radio_channel2_raw, radioChannelParameters[1]);
  radio_channel3_normalized = normalizeRadioChannel(radio_channel3_raw, radioChannelParameters[2]);
  radio_channel4_normalized = normalizeRadioChannel(radio_channel4_raw, radioChannelParameters[3]);
  radio_channel5_normalized = normalizeRadioChannel(radio_channel5_raw, radioChannelParameters[4]);
  radio_channel6_normalized = normalizeRadioChannel(radio_channel6_raw, radioChannelParameters[5]);
  radio_channel7_normalized = normalizeRadioChannel(radio_channel7_raw, radioChannelParameters[6]);
  radio_channel8_normalized = normalizeRadioChannel(radio_channel8_raw, radioChannelParameters[7]);
}

bool takeNewRadioInput() {
  SharedStateGuard guard;
  const bool fresh = newRadioInput;
  newRadioInput = false;
  return fresh;
}

void refreshRadioNormalization() {
  SharedStateGuard guard;
  if (radioInputValid()) updateRadioNormalized();
}

#if COFLY_BUILD_HIL
void resetInjectedRadio() {
  pendingRadio = {};
  controlRadio = {};
  newRadioInput = false;
}

void injectRadioFrame(const float (&channels)[8]) {
  const auto now = radioTimeUs();
  ReceiverFrame frame{};
  for (unsigned i=0; i<8; ++i) frame.channels[i] = int(channels[i]);
  for (unsigned i=0; i<4; ++i) {
    frame.receivedAt[i] = now;
    frame.received[i] = true;
  }
  frame.sequence = pendingRadio.sequence + 1;
  pendingRadio = frame;
}
#endif
#if !defined(COFLY_BUILD_SIL)
bool pollRadioInput() {
  ReceiverFrame frame{};
#if defined USE_PPM_RX || defined USE_PWM_RX
  // GPIO edge ISRs may preempt FreeRTOS critical sections. Keep this hardware
  // snapshot short and restore the incoming interrupt mask.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    frame.channels[0] = channel_1_raw;
    frame.channels[1] = channel_2_raw;
    frame.channels[2] = channel_3_raw;
    frame.channels[3] = channel_4_raw;
    frame.channels[4] = channel_5_raw;
    frame.channels[5] = channel_6_raw;
    for (unsigned i = 0; i < 4; ++i) {
      frame.receivedAt[i] = radioReceivedAt[i];
      frame.received[i] = radioReceived[i];
    }
  }
#elif defined USE_SBUS_RX
#if COFLY_BUILD_HIL
  return false; // The simulation session injects the receiver channels directly.
#else
  uint8_t bytes[FrameRx::SbusSize];
  uint32_t now;
  if (!FrameRx::takeRadio(bytes, now)) return false;
  frame.failsafe = bytes[23] & 8;
  // SBUS packs sixteen little-endian 11-bit channels after the header.
  for (unsigned i = 0; i < 8; ++i) {
    const unsigned shift = (11 * i) % 8;
    const auto *p = bytes + 1 + (11 * i) / 8;
    const unsigned packed = p[0] | (p[1] << 8) | (p[2] << 16);
    frame.channels[i] = ((packed >> shift) & 0x7ffu) * 0.615f + 895.0f;
  }
  for (unsigned i = 0; i < 4; ++i) {
    frame.receivedAt[i] = now;
    frame.received[i] = true;
  }
#endif
#endif
  frame.sequence = pendingRadio.sequence + 1;
  pendingRadio = frame;
  return true;
}

#endif
bool latchRadioInput() {
  const ReceiverFrame &frame = pendingRadio;
  // The channel filter uses the previous filtered input between
  // SBUS frames; PWM/PPM instead use the latest measured pulse widths.
#if defined USE_SBUS_RX
  const bool hasInput = controlRadio.sequence != frame.sequence;
#else
  const bool hasInput = true;
#endif
  constexpr float b = 0.7f;
  int *const raw[] = {&radio_channel1_raw, &radio_channel2_raw, &radio_channel3_raw,
                      &radio_channel4_raw, &radio_channel5_raw, &radio_channel6_raw,
                      &radio_channel7_raw, &radio_channel8_raw};
  // Mixer may preempt Radio. Publish one consistent set for logging and tuning.
  SharedStateGuard guard;
  // 未收到可用的四通道输入时，不归一化初值，也不把无效数据写入滤波历史。
  if (!validRadioFrame(frame, radioTimeUs())) {
    for (bool &received : pendingRadio.received) received = false;
    controlRadio = frame;
    return false;
  }
  if (hasInput) {
    for (unsigned i = 0; i < 4; ++i) {
      // 按收帧时间判断连续性，超时唤醒和恢复帧先后到达时结果相同。
      const bool haveHistory = controlRadio.received[i] &&
          frame.receivedAt[i] - controlRadio.receivedAt[i] <= radioTimeoutUs;
      *raw[i] = haveHistory ? (1.0 - b) * *raw[i] + b * frame.channels[i] : frame.channels[i];
    }
    for (unsigned i = 4; i < 8; ++i) *raw[i] = frame.channels[i];
    controlRadio = frame;
    updateRadioNormalized();
    newRadioInput = true;
  }
  return hasInput;
}

#if !defined(COFLY_BUILD_SIL)
#if defined USE_PPM_RX || defined USE_PWM_RX
namespace {

// PPM/PWM 中断服务函数：只记录边沿时间和脉宽，不执行控制计算。

// PPM 上升沿中断：用帧间长间隔同步，再把后续脉宽写入各通道缓存。
void getPPM() {
  unsigned long dt_ppm;
  int trig = digitalRead(PPM_Pin);
  if (trig==1) { // 仅在上升沿测量相邻脉冲间隔。
    dt_ppm = micros() - time_ms;
    time_ms = micros();


    if (dt_ppm > 5000) { // 长间隔表示新的一帧开始。
      ppm_counter = 0;
    }

    if (ppm_counter == 1) { // 第 1 通道。
      channel_1_raw = dt_ppm;
      markRadioReceived(0);
    }

    if (ppm_counter == 2) { // 第 2 通道。
      channel_2_raw = dt_ppm;
      markRadioReceived(1);
    }

    if (ppm_counter == 3) { // 第 3 通道。
      channel_3_raw = dt_ppm;
      markRadioReceived(2);
    }

    if (ppm_counter == 4) { // 第 4 通道。
      channel_4_raw = dt_ppm;
      markRadioReceived(3);
    }

    if (ppm_counter == 5) { // 第 5 通道。
      channel_5_raw = dt_ppm;
      markRadioReceived(4);
    }

    if (ppm_counter == 6) { // 第 6 通道。
      channel_6_raw = dt_ppm;
      markRadioReceived(5);
    }

    ppm_counter = ppm_counter + 1;
  }
}

// 通道 1 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh1() {
  int trigger = digitalRead(ch1Pin);
  if(trigger == 1) {
    rising_edge_start_1 = micros();
  }
  else if(trigger == 0) {
    channel_1_raw = micros() - rising_edge_start_1;
    markRadioReceived(0);
  }
}

// 通道 2 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh2() {
  int trigger = digitalRead(ch2Pin);
  if(trigger == 1) {
    rising_edge_start_2 = micros();
  }
  else if(trigger == 0) {
    channel_2_raw = micros() - rising_edge_start_2;
    markRadioReceived(1);
  }
}

// 通道 3 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh3() {
  int trigger = digitalRead(ch3Pin);
  if(trigger == 1) {
    rising_edge_start_3 = micros();
  }
  else if(trigger == 0) {
    channel_3_raw = micros() - rising_edge_start_3;
    markRadioReceived(2);
  }
}

// 通道 4 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh4() {
  int trigger = digitalRead(ch4Pin);
  if(trigger == 1) {
    rising_edge_start_4 = micros();
  }
  else if(trigger == 0) {
    channel_4_raw = micros() - rising_edge_start_4;
    markRadioReceived(3);
  }
}

// 通道 5 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh5() {
  int trigger = digitalRead(ch5Pin);
  if(trigger == 1) {
    rising_edge_start_5 = micros();
  }
  else if(trigger == 0) {
    channel_5_raw = micros() - rising_edge_start_5;
    markRadioReceived(4);
  }
}

// 通道 6 PWM 边沿中断：记录上升沿，并在下降沿保存脉宽（μs）。
void getCh6() {
  int trigger = digitalRead(ch6Pin);
  if(trigger == 1) {
    rising_edge_start_6 = micros();
  }
  else if(trigger == 0) {
    channel_6_raw = micros() - rising_edge_start_6;
    markRadioReceived(5);
  }
}
} // namespace
#endif
#endif // !COFLY_BUILD_SIL
