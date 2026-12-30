#include "hil/hil_clock.h"
#include "control/roll_common/roll_feedback.h"
#if COFLY_BUILD_HIL
#include "hil/hil_serial_hooks.h"
#endif
#include "telemetry/diagnostic_frame.h"
#include "math/units.h"
#include "links/interaircraft_comm.h"
#include "config/aircraft_config.h"
#include "config/serial_config.h"
#include "system/frame_rx.h"
#include <cstring>
#include <cstddef>

// 各机姿态角，单位 rad，顺序滚转/俯仰/偏航。
float att_B[3], att_C[3], att_D[3], att_E[3], att_F[3], att_G[3];
float ang_vel_B[3], ang_vel_C[3], ang_vel_D[3], ang_vel_E[3], ang_vel_F[3], ang_vel_G[3];

namespace {
int32_t commandLinkDebug = 1;
int32_t sensorLinkDebug = 0;

// Links is the only writer. Record the incoming pair before stamping a forwarded
// command with this board's times for the opposite physical port.
LinkLogTimes linkTimes;
LinkTimestamps *portTimes(Stream *port) {
  if (port == &LeftLinkSerial) return &linkTimes.left;
  if (port == &RightLinkSerial) return &linkTimes.right;
  return nullptr;
}

void recordReception(Stream *port, uint32_t receivedUs, uint32_t peerSendUs, uint32_t peerReceiveUs) {
  if (auto *times = portTimes(port)) {
    times->localReceiveUs = receivedUs;
    times->peerSendUs = peerSendUs;
    times->peerReceiveUs = peerReceiveUs;
  }
}
} // namespace

void resetLinkLogTimes() { linkTimes = {}; }
// Logger copies these fields inside the same critical section as the rest of its snapshot.
LinkLogTimes lastLinkLogTimes() { return linkTimes; }

int32_t &commandLinkDebugSetting() { return commandLinkDebug; }
int32_t &sensorLinkDebugSetting() { return sensorLinkDebug; }

void AircraftCommandLink::configure(Stream *output, Stream *input,
                                    unsigned int ownAircraftLevel) {
  *this = AircraftCommandLink{};
  transmitPort = output;
  receivePort = input;
  localAircraftLevel = ownAircraftLevel;
}

bool AircraftCommandLink::setCommandLink(unsigned int index, const SlaveCommand &command) {
  if (index >= CHILD_COUNT || command.mode < MANUAL_MODE || command.mode > STABILIZE_MODE)
    return false;
  const ActuatorCommand &output = command.masterContribution;
  // 分配层已统一舵面下偏为正；通信只编码数值，不引入安装方向或额外取反。
  const float values[] = {output.aileron1, output.aileron2, output.throttle,
                          output.rudder, output.elevator};
  // 在写缓存前检查所有浮点输入；位检查不受 release 的 -ffast-math 影响。
  const auto finite = [](float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
  };
  for (float value : values) if (!finite(value)) return false;
  // 与解码的 float32 毫弧度步长一致；避免 -ffast-math 的倒数乘法
  // 让有效的最大编码回读后因一个浮点舍入位而被拒绝。
  constexpr float angleStep = 1.0f / CommandPayload::ANGLE_SCALE;
  if (!finite(command.target.pitch) || command.target.pitch < -32768.0f * angleStep ||
      command.target.pitch > 32767.0f * angleStep) return false;
  const auto encode = [](float value) -> int16_t {
    // 先限幅再缩放和取最近整数，避免大输入溢出；负值也使用对称舍入。
    if (value >= 32767.0f / CONTROL_OUTPUT_SCALE) return 32767;
    if (value <= -32768.0f / CONTROL_OUTPUT_SCALE) return -32768;
    const float scaled = value * CONTROL_OUTPUT_SCALE;
    return static_cast<int16_t>(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));
  };
  const unsigned offset = index * 5;
  for (unsigned field = 0; field < 5; ++field)
    commandPayload.controlOutputs[offset + field] = encode(values[field]);
  const float scaledPitch = command.target.pitch * CommandPayload::ANGLE_SCALE;
  if (aircraftCount() != 3 || index != 2)
    commandPayload.pitchAngles[index] = static_cast<int16_t>(
        scaledPitch + (scaledPitch >= 0.0f ? 0.5f : -0.5f));
  if (aircraftCount() == 3 && index == 0)
    commandPayload.pitchAngles[2] = command.mode == STABILIZE_MODE && command.suppressRollDamping
        ? CommandPayload::NO_LOCAL_DAMPING : 0;
  commandPayload.controlMode = static_cast<uint8_t>(command.mode);
  return true;
}

// 左右命令链直接复制协议结构体；帧长度自动随 CommandPayload 调整。
void AircraftCommandLink::sendPreparedChildCommands(uint32_t generation) {
  if (!transmitPort || generation == lastTransmitGeneration)
    return;
  if (receivePort && !dataReceived)
    // 配有上级输入的对象不能在首个有效命令到达前发送默认缓存。
    return;
#if COFLY_BUILD_HIL
  if (!Hil::serialTxAllowed(Hil::LinkKind::Command, this)) return;
#endif
  blocked = true;
  if (transmitPort->availableForWrite() < static_cast<int>(FRAME_SIZE)) {
#if COFLY_BUILD_HIL
    Hil::serialFault(Hil::SerialFault::TxCapacity);
#endif
    return;
  }

  uint8_t buffer[FRAME_SIZE] = {};
  buffer[0] = 0x55;
  buffer[1] = 0x60;
  auto *times = portTimes(transmitPort);
  commandPayload.receiveTimeUs = times ? times->localReceiveUs : 0;
  const uint32_t sendUs = interaircraftClockUs();
  commandPayload.sendTimeUs = sendUs;
  std::memcpy(buffer + HEADER_SIZE, &commandPayload, sizeof(commandPayload));
  uint8_t checksum = 0;
  for (size_t index = 0; index < FRAME_SIZE - CHECKSUM_SIZE; ++index)
    checksum += buffer[index];
  buffer[FRAME_SIZE - CHECKSUM_SIZE] = checksum;
  const auto submitted = transmitPort->write(buffer, sizeof(buffer));
#if COFLY_BUILD_HIL
  Hil::serialSubmitted(Hil::LinkKind::Command, this, buffer, sizeof(buffer), submitted);
#endif
  if (submitted == sizeof(buffer)) {
    blocked = false;
    lastTransmitGeneration = generation;
    if (times) times->localSendUs = sendUs;
    ++sentFrames;
  }
}

// 完整帧校验通过后才更新命令属性；半帧和坏帧保留上一份有效命令。
void AircraftCommandLink::receiveCommandData(int debug) {
  if (!receivePort)
    return;
#if COFLY_BUILD_HIL
  if (!Hil::serialRxAllowed(Hil::LinkKind::Command, this)) return;
#endif
  for (unsigned n = 0; n < 128; ++n) {
    uint32_t receivedMs, receivedUs, sequence;
#if !COFLY_BUILD_HIL
    static_assert(FRAME_SIZE == FrameRx::CommandSize, "Flight UART framing changed");
    if (receivePort == &LeftLinkSerial || receivePort == &RightLinkSerial) {
      if (n || !FrameRx::takeLink(receivePort == &LeftLinkSerial, receiveBuffer, FRAME_SIZE,
                                  receivedMs, sequence, &receivedUs)) break;
    } else
#endif
    {
      if (!receivePort->available()) break;
      const uint8_t byte = static_cast<uint8_t>(receivePort->read());
#if COFLY_BUILD_HIL
      if (!Hil::serialReadByte(Hil::LinkKind::Command, this)) return;
#endif
      if (receivePosition == 0 && byte != 0x55)
        continue;
      if (receivePosition == 1 && byte != 0x60) {
        // 连续两个 0x55 时，第二个仍可作为下一帧起点。
        receivePosition = byte == 0x55 ? 1 : 0;
        continue;
      }
      receiveBuffer[receivePosition++] = byte;
      if (receivePosition != FRAME_SIZE)
        continue;
      receivePosition = 0;
      uint8_t checksum = 0;
      for (unsigned int index = 0; index < FRAME_SIZE - 1; ++index)
        checksum += receiveBuffer[index];
      if (checksum != receiveBuffer[FRAME_SIZE - 1]) {
#if COFLY_BUILD_HIL
        Hil::serialFault(Hil::SerialFault::Checksum);
#endif
        continue;
      }
#if COFLY_BUILD_HIL
      if (!Hil::serialAcceptFrame(Hil::LinkKind::Command, this, receiveBuffer, FRAME_SIZE)) return;
#endif
      receivedMs = interaircraftClockMs();
      receivedUs = interaircraftClockUs();
      sequence = receivedGeneration + 1;
    }
    // An invalid mode must not replace a pending valid relay frame.
    if (localAircraftLevel < 2 || localAircraftLevel > CHILD_COUNT + 1 ||
        receiveBuffer[HEADER_SIZE] > static_cast<uint8_t>(STABILIZE_MODE)) continue;
    std::memcpy(&commandPayload, receiveBuffer + HEADER_SIZE, sizeof(commandPayload));
    recordReception(receivePort, receivedUs, commandPayload.sendTimeUs, commandPayload.receiveTimeUs);
    dataReceived = true;
    lastCommandMs = receivedMs;
    receivedGeneration = sequence;
    forwardReceivedChildCommands();
    getCommandLink();
    printReceivedData(debug);
  }
}

const SlaveCommand &AircraftCommandLink::getCommandLink() {
  // A 机没有本机槽位；无效层级或模式保留最近一次有效解码结果。
  if (localAircraftLevel < 2 || localAircraftLevel > CHILD_COUNT + 1 ||
      commandPayload.controlMode > static_cast<uint8_t>(STABILIZE_MODE)) return parsedCommand;
  const unsigned localSlot = localAircraftLevel - 2;
  const unsigned offset = localSlot * 5;
  SlaveCommand command;
  command.mode = static_cast<FlightMode>(commandPayload.controlMode);
  command.suppressRollDamping = aircraftCount() == 3 && localSlot == 0 && command.mode == STABILIZE_MODE &&
      commandPayload.pitchAngles[2] == CommandPayload::NO_LOCAL_DAMPING;
  command.target.pitch = commandPayload.pitchAngles[localSlot] / CommandPayload::ANGLE_SCALE;
  command.masterContribution.aileron1 = commandPayload.controlOutputs[offset] / CONTROL_OUTPUT_SCALE;
  command.masterContribution.aileron2 = commandPayload.controlOutputs[offset + 1] / CONTROL_OUTPUT_SCALE;
  command.masterContribution.throttle = commandPayload.controlOutputs[offset + 2] / CONTROL_OUTPUT_SCALE;
  command.masterContribution.rudder = commandPayload.controlOutputs[offset + 3] / CONTROL_OUTPUT_SCALE;
  command.masterContribution.elevator = commandPayload.controlOutputs[offset + 4] / CONTROL_OUTPUT_SCALE;
  parsedCommand = command;
  return parsedCommand;
}

void AircraftCommandLink::forwardReceivedChildCommands() {
  if (!receivePort || !dataReceived)
    return;
  // 保留完整协议数据和固定槽位，不清零、不移位、不重复量化角度。
  sendPreparedChildCommands(receivedGeneration);
}

void AircraftCommandLink::printReceivedData(int enabled) {
  if (enabled != 1 || interaircraftClockMs() - lastDebugMs < 100u) return;
  lastDebugMs = interaircraftClockMs();
  DiagnosticFrame output;
  output.printf("\n=== 帧#%lu ===\n", static_cast<unsigned long>(receivedGeneration));
  output.printf("controlMode: %u\n", static_cast<unsigned>(commandPayload.controlMode));
  output.print("controlOutputs ([-1,1]): ");
  for (int16_t value : commandPayload.controlOutputs) output.printf("%d ", static_cast<int>(value/CONTROL_OUTPUT_SCALE));
  output.print("\npitchAngles (deg): ");
  for (unsigned i = 0; i < (aircraftCount() == 3 ? 1u : CHILD_COUNT); ++i)
    output.printf("%.3f ", Units::toDegrees(commandPayload.pitchAngles[i] / CommandPayload::ANGLE_SCALE));
  if (aircraftCount() == 3)
    output.printf("suppressRollDamping=%d", parsedCommand.suppressRollDamping);
  output.println("\n=============");
  output.send();
}


void AircraftSensorLink::configure(Stream *output, Stream *input, bool isLeft) {
  *this = AircraftSensorLink{};
  transmitPort = output;
  receivePort = input;
  expectedLeft = sensorPayload.isLeft = isLeft;
}

// 每个对象只保存自己串口的半帧；校验通过后复制协议数据并统一发布。
bool AircraftSensorLink::receiveSensorData(AircraftPeerState &peers, int debug) {
  if (!receivePort) return false;
  bool updated = false;
#if COFLY_BUILD_HIL
  if (!Hil::serialRxAllowed(Hil::LinkKind::Sensor, this)) return false;
#endif
  for (unsigned n = 0; n < 128; ++n) {
    uint32_t receivedMs, receivedUs, sequence;
#if !COFLY_BUILD_HIL
    static_assert(FRAME_SIZE == FrameRx::StateSize, "Flight UART framing changed");
    if (receivePort == &LeftLinkSerial || receivePort == &RightLinkSerial) {
      if (n || !FrameRx::takeLink(receivePort == &LeftLinkSerial, receiveBuffer, FRAME_SIZE,
                                  receivedMs, sequence, &receivedUs)) break;
    } else
#endif
    {
      if (!receivePort->available()) break;
      const uint8_t byte = static_cast<uint8_t>(receivePort->read());
#if COFLY_BUILD_HIL
      if (!Hil::serialReadByte(Hil::LinkKind::Sensor, this)) return false;
#endif
      if (receivePosition == 0 && byte != 0x55)
        continue;
      if (receivePosition == 1 && byte != 0x71) {
        receivePosition = byte == 0x55 ? 1 : 0;
        continue;
      }
      receiveBuffer[receivePosition++] = byte;
      if (receivePosition != FRAME_SIZE)
        continue;
      receivePosition = 0;
      uint8_t checksum = 0;
      for (size_t index = 0; index < FRAME_SIZE - CHECKSUM_SIZE; ++index)
        checksum += receiveBuffer[index];
      if (checksum != receiveBuffer[FRAME_SIZE - 1]) {
#if COFLY_BUILD_HIL
        Hil::serialFault(Hil::SerialFault::Checksum);
#endif
        continue;
      }
#if COFLY_BUILD_HIL
      if (!Hil::serialAcceptFrame(Hil::LinkKind::Sensor, this, receiveBuffer, FRAME_SIZE)) return false;
#endif
      receivedMs = interaircraftClockMs();
      receivedUs = interaircraftClockUs();
      sequence = receivedFrameCount + 1;
    }
    // 在复制为 bool 前验证其线上表示，避免读取非法 bool 值。
    if (receiveBuffer[HEADER_SIZE + offsetof(SensorPayload, isLeft)] != static_cast<uint8_t>(expectedLeft))
      continue;
    std::memcpy(&sensorPayload, receiveBuffer + HEADER_SIZE, sizeof(sensorPayload));
    recordReception(receivePort, receivedUs, sensorPayload.sendTimeUs, sensorPayload.receiveTimeUs);
    getSensorLink(peers);
    if (aircraftCount() == 3) {
      auto &d = peers.dynamics[expectedLeft ? 0 : 1];
      d.valid = sensorPayload.relativeAngles[0] == SensorPayload::IBS_V1;
      d.acceleration = sensorPayload.relativeAngles[1] / 500.0f;
      d.coupling = sensorPayload.relativeAngles[2] / 10000.0f;
      d.receivedUs = receivedUs;
    }
    updated = dataReceived = true;
    receivedFrameCount = sequence;
    lastReceiveTimeMs = receivedMs;
    printReceivedData(debug);
  }
  return updated;
}

// 仅此处把协议值转换为控制/日志使用的单位，按包内左右标志统一处理。
void AircraftSensorLink::getSensorLink(AircraftPeerState &peers) {
  for (unsigned index = 0; index < CHILD_COUNT; ++index) {
    const unsigned peer = 2 * index + (sensorPayload.isLeft ? 0 : 1);
    peers.attitude[peer][0] = sensorPayload.rollAngles[index] / SensorPayload::ANGLE_SCALE;
    peers.attitude[peer][1] = sensorPayload.pitchAngles[index] / SensorPayload::ANGLE_SCALE;
    peers.attitude[peer][2] = sensorPayload.yawAngles[index] / SensorPayload::ANGLE_SCALE;
    peers.rollRate[peer] = sensorPayload.rollRates[index] / SensorPayload::ANGLE_SCALE;
  }
}

void AircraftSensorLink::printReceivedData(int enabled) {
  if (enabled != 1 || interaircraftClockMs() - lastDebugMs < 100u) return;
  lastDebugMs = interaircraftClockMs();
  DiagnosticFrame output;
  output.printf("\n=== Sensor frame #%lu ===\n",
                   static_cast<unsigned long>(receivedFrameCount));
  output.printf("isLeft: %u\n", sensorPayload.isLeft ? 1u : 0u);
  if (aircraftCount() == 3 && sensorPayload.relativeAngles[0] == SensorPayload::IBS_V1) {
    output.printf("IBS p_dot (rad/s^2): %.3f, phi_dot-p (rad/s): %.4f",
                  sensorPayload.relativeAngles[1] / 500.0f, sensorPayload.relativeAngles[2] / 10000.0f);
  } else {
    output.print("relativeAngles (deg): ");
    for (int16_t value : sensorPayload.relativeAngles)
      output.printf("%.3f ", Units::toDegrees(value / SensorPayload::ANGLE_SCALE));
  }
  output.print("\nrollRates (deg/s): ");
  for (int16_t value : sensorPayload.rollRates)
    output.printf("%.3f ", Units::toDegrees(value / SensorPayload::ANGLE_SCALE));
  output.print("\nrollAngles (deg): ");
  for (int16_t value : sensorPayload.rollAngles)
    output.printf("%.3f ", Units::toDegrees(value / SensorPayload::ANGLE_SCALE));
  output.print("\npitchAngles (deg): ");
  for (int16_t value : sensorPayload.pitchAngles)
    output.printf("%.3f ", Units::toDegrees(value / SensorPayload::ANGLE_SCALE));
  output.print("\nyawAngles (deg): ");
  for (int16_t value : sensorPayload.yawAngles)
    output.printf("%.3f ", Units::toDegrees(value / SensorPayload::ANGLE_SCALE));
  output.println("\n=============");
  output.send();
}

// 汇总本机和下游状态；固定槽位不移位，转换为协议类型后再复制发送。
void AircraftSensorLink::setSensorLink(const LocalLinkState &local, const AircraftPeerState &peers) {
  const bool left = aircraftIsLeft();
  sensorPayload.isLeft = left;
  const unsigned int localSlot = static_cast<unsigned int>((aircraftId() - 2) / 2);
  const auto encode = [](float value) -> int16_t {
    // 状态不能拒绝整帧：非有限测量置零，超量程饱和，防止 int16 转换溢出。
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    if ((bits & 0x7f800000u) == 0x7f800000u) return 0;
    if (value >= 32767.0f / SensorPayload::ANGLE_SCALE) return 32767;
    if (value <= -32768.0f / SensorPayload::ANGLE_SCALE) return -32768;
    const float scaled = value * SensorPayload::ANGLE_SCALE;
    return static_cast<int16_t>(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));
  };
  for (unsigned int index = 0; index < CHILD_COUNT; ++index) {
    float relativeAngle = 0;
    float roll = 0;
    float pitch = 0;
    float rate = 0;
    float yaw = 0;
    if (index == localSlot) {
      roll = local.attitude[0];
      pitch = local.attitude[1];
      rate = local.rollRate;
      yaw = local.attitude[2];
    } else if (index > localSlot) {
      const unsigned peer = 2 * index + (left ? 0 : 1);
      roll = peers.attitude[peer][0];
      pitch = peers.attitude[peer][1];
      rate = peers.rollRate[peer];
      yaw = peers.attitude[peer][2];
      const float previousRoll = index - 1 == localSlot ? local.attitude[0] : peers.attitude[peer - 2][0];
      // 保留相邻 IMU 原始滚转角差，不用量化后的协议角度计算；MT6701 仅记录。
      relativeAngle = roll - previousRoll;
    }
    sensorPayload.relativeAngles[index] = encode(relativeAngle);
    sensorPayload.rollRates[index] = encode(rate);
    sensorPayload.rollAngles[index] = encode(roll);
    sensorPayload.pitchAngles[index] = encode(pitch);
    sensorPayload.yawAngles[index] = encode(yaw);
  }
  if (aircraftCount() == 3 && finiteRollValue(local.rollAcceleration) &&
      finiteRollValue(local.rollCoupling) && finiteRollValue(local.attitude[0]) &&
      finiteRollValue(local.rollRate) && fabsf(local.rollCoupling) <= 3.2767f &&
      fabsf(local.rollAcceleration) <= 65.534f) {
    sensorPayload.relativeAngles[0] = SensorPayload::IBS_V1;
    sensorPayload.relativeAngles[1] = encode(0.5f * local.rollAcceleration);
    sensorPayload.relativeAngles[2] = encode(10.0f * local.rollCoupling);
  }
}

void AircraftSensorLink::forwardReceivedChildSensors(const LocalLinkState &local, const AircraftPeerState &peers,
                                                    uint32_t generation) {
  if (!receivePort || !transmitPort || generation == lastTransmitGeneration)
    return;
#if COFLY_BUILD_HIL
  if (!Hil::serialTxAllowed(Hil::LinkKind::Sensor, this)) return;
#endif
  blocked = true;
  if (transmitPort->availableForWrite() < static_cast<int>(FRAME_SIZE)) {
#if COFLY_BUILD_HIL
    Hil::serialFault(Hil::SerialFault::TxCapacity);
#endif
    return;
  }
  setSensorLink(local, peers);

  uint8_t buffer[FRAME_SIZE] = {};
  buffer[0] = 0x55;
  buffer[1] = 0x71;
  auto *times = portTimes(transmitPort);
  sensorPayload.receiveTimeUs = times ? times->localReceiveUs : 0;
  const uint32_t sendUs = interaircraftClockUs();
  sensorPayload.sendTimeUs = sendUs;
  std::memcpy(buffer + HEADER_SIZE, &sensorPayload, sizeof(sensorPayload));
  uint8_t checksum = 0;
  for (size_t index = 0; index < FRAME_SIZE - CHECKSUM_SIZE; ++index)
    checksum += buffer[index];
  buffer[FRAME_SIZE - CHECKSUM_SIZE] = checksum;
  const auto submitted = transmitPort->write(buffer, sizeof(buffer));
#if COFLY_BUILD_HIL
  Hil::serialSubmitted(Hil::LinkKind::Sensor, this, buffer, sizeof(buffer), submitted);
#endif
  if (submitted == sizeof(buffer)) {
    blocked = false;
    lastTransmitGeneration = generation;
    if (times) times->localSendUs = sendUs;
    ++sentFrames;
  }
}
