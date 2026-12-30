#pragma once

#include <Arduino.h>
#include <type_traits>
#include "control/control_types.h"

// Physical port timestamps for logging only. Peer values come from the last valid RX.
struct LinkTimestamps {
  uint32_t localSendUs = 0, localReceiveUs = 0;
  uint32_t peerSendUs = 0, peerReceiveUs = 0;
};
struct LinkLogTimes { LinkTimestamps left, right; };
void resetLinkLogTimes();
LinkLogTimes lastLinkLogTimes();

// 每个对象管理一条命令链；A 使用 left/right，从机只使用所在侧对象。
class AircraftCommandLink {
public:
  AircraftCommandLink() = default;
  // 对象绑定一个下游输出，逐版本发送；链路层级：A=1，B/C=2，D/E=3，F/G=4。
  void configure(Stream *output, Stream *input, unsigned int ownAircraftLevel = 1);
  // 输入为 PWM 缩放前的逻辑控制输出；目标角为 rad，线上步长为 0.001 rad。
  bool setCommandLink(unsigned int index, const SlaveCommand &command);
  const SlaveCommand &getCommandLink();
  bool pending(uint32_t generation) const { return generation != lastTransmitGeneration; }
  void sendPreparedChildCommands(uint32_t generation);
  void receiveCommandData(int debug);
  void forwardReceivedChildCommands();

  bool needsRetry() const { return blocked; }
  bool hasReceivedData() const { return dataReceived; }
  uint32_t sentCount() const { return sentFrames; }
  uint32_t receivedCount() const { return receivedGeneration; }
  uint32_t lastValidCommandMs() const { return lastCommandMs; }

private:
  static constexpr unsigned int CHILD_COUNT = 3;
  static constexpr size_t HEADER_SIZE = 2;
  static constexpr size_t CHECKSUM_SIZE = 1;

  static constexpr float CONTROL_OUTPUT_SCALE = 4096.0f; // int16 定点，分辨率 1/4096，范围约 ±8。

  // 仅包含线上字段，按声明顺序紧密排列；各机使用相同定义和小端编码。
  // 增删或修改字段时，同步更新 setCommandLink、getCommandLink 和 printReceivedData。
#pragma pack(push, 1)
  struct CommandPayload {
    static constexpr float ANGLE_SCALE = 1000.0f;
    static constexpr int16_t NO_LOCAL_DAMPING = 0x4944; // 三机专用，复用空闲的 pitchAngles[2]。
    uint8_t controlMode = MANUAL_MODE;
    // 每槽位依次为副翼1、副翼2、油门、方向舵、升降舵，int16 定点逻辑量（真实值 ×4096）；副翼和升降舵均下偏为正。
    // 原构造函数的低油门默认值移到载荷初始化，不在构造函数中处理协议。
    int16_t controlOutputs[CHILD_COUNT * 5] = {
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    int16_t pitchAngles[CHILD_COUNT] = {}; // 0.001 rad；范围 [-32.768, 32.767] rad。
    uint32_t sendTimeUs = 0, receiveTimeUs = 0;
  };
#pragma pack(pop)
  static_assert(std::is_trivially_copyable<CommandPayload>::value,
                "Command payload must support byte copying");
  static constexpr size_t FRAME_SIZE = HEADER_SIZE + sizeof(CommandPayload) + CHECKSUM_SIZE;
  CommandPayload commandPayload{};
  // 解码结果与链路对象同寿命，getCommandLink() 返回其稳定引用。
  SlaveCommand parsedCommand{MANUAL_MODE, {}, {0, 0, 0, 0, 0}};
  static_assert(sizeof(int16_t) == 2 && sizeof(CommandPayload) == 45, "Command wire layout changed");

  bool dataReceived = false;
  bool blocked = false;
  Stream *transmitPort = nullptr;
  Stream *receivePort = nullptr;
  unsigned int localAircraftLevel = 1; // 链路层级：A=1，B/C=2，D/E=3，F/G=4；减 2 得到链内槽位。
  uint8_t receiveBuffer[FRAME_SIZE] = {};
  size_t receivePosition = 0;
  uint32_t lastCommandMs = 0, receivedGeneration = 0;
  uint32_t lastTransmitGeneration = 0, sentFrames = 0, lastDebugMs = 0;

  void printReceivedData(int enabled);
};

// SD 参数绑定到此设置；1 以最高 10 Hz 打印有效命令帧，0 关闭，修改立即生效。
int32_t &commandLinkDebugSetting();
// 身份参数加载后绑定串口；单机保持命令链禁用。
void initializeCommandLinks();

struct LocalLinkState {
  float attitude[3]{};
  float rollRate = 0;
  float rollAcceleration = 0, rollCoupling = 0;
};

// 每个对象管理一条状态链；A 使用 left/right，从机只使用所在侧对象。
class AircraftSensorLink {
public:
  void configure(Stream *output, Stream *input, bool isLeft);
  bool receiveSensorData(AircraftPeerState &peers, int debug);
  void forwardReceivedChildSensors(const LocalLinkState &local, const AircraftPeerState &peers,
                                   uint32_t generation);

  bool needsRetry() const { return blocked; }
  bool hasReceivedData() const { return dataReceived; }
  uint32_t sentCount() const { return sentFrames; }
  uint32_t receivedCount() const { return receivedFrameCount; }
  uint32_t lastReceivedAtMs() const { return lastReceiveTimeMs; }
  static constexpr uint32_t FRESH_INTERVAL_MS = 1000;

private:
  static constexpr unsigned int CHILD_COUNT = 3;
  static constexpr size_t HEADER_SIZE = 2;
  static constexpr size_t CHECKSUM_SIZE = 1;

  // 修改协议时同步更新 setSensorLink、getSensorLink 和 printReceivedData。
#pragma pack(push, 1)
  struct SensorPayload {
    static constexpr float ANGLE_SCALE = 1000.0f;
    // 仅三机：三个无需转发关节差的槽位保存标记、p_dot 和 phi_dot-p。
    static constexpr int16_t IBS_V1 = 0x4941;
    bool isLeft = false; // 左链 true（B/D/F），右链 false（C/E/G）。
    int16_t relativeAngles[CHILD_COUNT] = {}; // 0.001 rad，相邻 IMU 滚转角差。
    int16_t rollRates[CHILD_COUNT] = {};      // 各发送机滤波后的滚转角速度，0.001 rad/s。
    int16_t rollAngles[CHILD_COUNT] = {};     // 0.001 rad。
    int16_t pitchAngles[CHILD_COUNT] = {};    // 0.001 rad。
    int16_t yawAngles[CHILD_COUNT] = {};      // 0.001 rad。
    uint32_t sendTimeUs = 0, receiveTimeUs = 0;
  };
#pragma pack(pop)
  static_assert(sizeof(bool) == 1 && sizeof(SensorPayload) == 39, "Sensor wire layout changed");
  static_assert(std::is_trivially_copyable<SensorPayload>::value,
                "Sensor payload must support byte copying");
  static constexpr size_t FRAME_SIZE = HEADER_SIZE + sizeof(SensorPayload) + CHECKSUM_SIZE;
  SensorPayload sensorPayload{};
  bool blocked = false;
  Stream *transmitPort = nullptr;
  Stream *receivePort = nullptr;
  uint8_t receiveBuffer[FRAME_SIZE] = {};
  size_t receivePosition = 0;
  bool dataReceived = false, expectedLeft = false;
  uint32_t lastReceiveTimeMs = 0;
  uint32_t lastTransmitGeneration = 0, sentFrames = 0, lastDebugMs = 0;
  uint32_t receivedFrameCount = 0;

  void getSensorLink(AircraftPeerState &peers);
  void setSensorLink(const LocalLinkState &local, const AircraftPeerState &peers);

  void printReceivedData(int enabled);
};

int32_t &sensorLinkDebugSetting();
void initializeSensorLinks();
namespace CommandLinks { extern AircraftCommandLink *left, *right; }
namespace SensorLinks { extern AircraftSensorLink *left, *right; }
namespace LinkWork {
constexpr uint8_t ReceiveState = 1, ReceiveCommand = 2, SendState = 4, SendCommand = 8;
}
uint8_t serviceFlightLinks(uint8_t work, AircraftPeerState &peers);
// Only Links accesses UARTs. Each publisher replaces a pending snapshot.
uint8_t pollFlightLinks(AircraftPeerState &peers);
bool flightLinkWritePending();
SlaveCommand latestParentCommand();
void latchInteraircraftInputs();
bool publishLocalImuState();
void publishLocalState(const LocalLinkState &local);
bool publishChildCommands(uint32_t revision);

bool isSensorDataFresh(bool left);
// Reception on this board. A relayed frame cannot date an individual remote IMU sample.
struct LinkReceiveTimes {
  uint32_t leftMs, rightMs, parentMs;
};
LinkReceiveTimes lastLinkReceiveTimes();
struct LinkFrameCounts {
  uint32_t leftRx, rightRx, parentRx;
  uint32_t stateTx, leftTx, rightTx;
};
LinkFrameCounts linkFrameCounts();

// 最新链路测量供显示和无新输出时的日志使用。控制器使用冻结的 AircraftPeerState。
// 各机姿态角，单位 rad，顺序滚转/俯仰/偏航。
extern float att_B[3], att_C[3], att_D[3], att_E[3], att_F[3], att_G[3];
// [0] 为发送机完成滤波的滚转反馈，单位 rad/s。协议仅传输这一轴。
extern float ang_vel_B[3], ang_vel_C[3], ang_vel_D[3], ang_vel_E[3], ang_vel_F[3], ang_vel_G[3];

void beginInteraircraftLinks();
