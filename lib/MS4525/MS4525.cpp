#include "MS4525.h"

bool MS4525read_Task::fetch(Frame &frame) {
  uint8_t bytes[4];
  const auto count = bus.requestFrom(uint8_t(0x28), uint8_t(sizeof(bytes)));
  lastReadBytes = bus.available();
  receivedAny |= lastReadBytes != 0;
  lastStatus = 0xff;
  if (count != sizeof(bytes) || lastReadBytes != sizeof(bytes)) {
    ++failedReads;
    return false;
  }
  for (uint8_t i = 0; i < sizeof(bytes); ++i) {
    const int value = bus.read();
    if (value < 0) {
      lastReadBytes = i;
      ++failedReads;
      return false;
    }
    bytes[i] = uint8_t(value);
  }
  frame.status = lastStatus = bytes[0] >> 6;
  frame.pressure = ((bytes[0] & 0x3f) << 8) | bytes[1];
  frame.temperature = (bytes[2] << 3) | (bytes[3] >> 5);
  if (frame.status == 1 || frame.status == 3) {
    ++statusErrors;
    return false;
  }
  // 总线中途释放时，1F FF FF FF 的压力像零点，温度却已满码。
  if (!frame.pressure || frame.pressure == 0x3fff ||
      !frame.temperature || frame.temperature == 0x7ff) {
    ++railErrors;
    return false;
  }
  return true;
}

bool MS4525read_Task::probe() {
  lastReadOk = receivedAny = false;
  Frame frame;
  return fetch(frame); // 探测允许旧帧，不把它发布为新压力。
}

bool MS4525read_Task::readMS4525() {
  const uint32_t startedUs = micros();
  lastReadOk = receivedAny = false;
  Frame first, check;
  if (!fetch(first)) return false;
  if (first.status == 2) {
    ++staleReads;
    return false;
  }

  // 紧接着复读。期间可能已完成新转换，允许新帧或旧帧。
  // 比较计数差，避免真实值跨越字节边界时误判，只计入第一份样本。
  if (!fetch(check)) return false;
  if (uint32_t(micros() - startedUs) >= 20000u) {
    ++lateReads;
    return false;
  }
  if (abs(int(first.pressure) - int(check.pressure)) > 0xff ||
      first.temperature != check.temperature) {
    ++pairErrors;
    return false;
  }
  lastStatus = first.status;
  lastPressureCounts = first.pressure;
  // ±1 psi，A 型输出 10%～90%。
  MS4525_param.pressure = (first.pressure - 8191.5f) / (0.4f * 16383.f);
  MS4525_param.temperature = first.temperature * 200.f / 2047.f - 50.f;
  ++successfulReads;
  lastReadOk = true;
  return true;
}
