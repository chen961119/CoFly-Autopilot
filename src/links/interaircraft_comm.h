#pragma once
#include "control/control_types.h"
#include "config/hil_config.h"
#include "config/aircraft_config.h"
#include "links/can_fd_driver.h"

// 兼容已有日志列。CAN 数据帧无对端软件时间，peer* 字段保持 0。
struct LinkTimestamps {
  uint32_t localSendUs = 0, localReceiveUs = 0;
  uint32_t peerSendUs = 0, peerReceiveUs = 0;
};
struct LinkLogTimes {
  LinkTimestamps left, right;
  struct { uint32_t id = 0, localUs = 0; } canSync;
};
LinkLogTimes lastLinkLogTimes();

struct LocalLinkState {
  float attitude[3]{};
  float rates[3]{};
  float rollAcceleration = 0, rollCoupling = 0;
};

// B..G 的指令分别使用 0x102..0x107，飞行模式在载荷内。
class AircraftCommandLink {
public:
  static bool setCommandLink(unsigned slot, const SlaveCommand &command, CanFdDriver::Frame &frame);
  static bool getCommandLink(const CanFdDriver::Frame &frame, SlaveCommand &command);
private:
#pragma pack(push, 1)
  struct CommandPayload {
    uint8_t controlMode;
    float controlOutputs[5]; // 左副翼、右副翼、油门、方向舵、升降舵
    float pitchAngle;        // rad
    uint8_t pitchController; // 0 旧帧，0x80 PID，0x81 INDI
    uint8_t damping;         // 仅三机增稳可用，0 表示沿用本机阻尼
    uint8_t padding[5];
  };
#pragma pack(pop)
  static_assert(sizeof(CommandPayload) == 32);
};

// B..G 分别使用 0x182..0x187。每架飞机广播本机的三个角和三个角速度。
class AircraftSensorLink {
public:
  static constexpr uint32_t FRESH_INTERVAL_MS = 1000;
  static constexpr uint8_t STATE_BYTES = aircraftCount() == 3 ? 32 : 24;
  static bool setSensorLink(const LocalLinkState &local, CanFdDriver::Frame &frame);
  static bool getSensorLink(unsigned slot, const CanFdDriver::Frame &frame, AircraftPeerState &peers);
private:
  struct SensorPayload {
    float roll, pitch, yaw; // rad
    float p, q, r;          // rad/s
    float rollAcceleration, rollCoupling; // 三机扩展，rad/s²、rad/s
  };
  static_assert(sizeof(SensorPayload) == 32);
};

int32_t &commandLinkDebugSetting();
int32_t &sensorLinkDebugSetting();
void resetInteraircraftLinks();
bool beginInteraircraftLinks();

namespace LinkWork {
constexpr uint8_t ReceiveState = 1, ReceiveCommand = 2, SendState = 4, SendCommand = 8;
}
uint8_t serviceFlightLinks(uint8_t work, AircraftPeerState &peers);
uint8_t receivedLinkSides();
// Only Links accesses the transport. Each publisher replaces a pending snapshot.
uint8_t pollFlightLinks(AircraftPeerState &peers);
bool flightLinkWritePending();
SlaveCommand latestParentCommand();
void latchInteraircraftInputs();
bool publishLocalImuState();
void publishLocalState(const LocalLinkState &local);
bool publishChildCommands(uint32_t revision);

bool isSensorDataFresh(bool left);
// Reception on this board.
struct LinkReceiveTimes {
  uint32_t leftMs, rightMs, parentMs;
};
LinkReceiveTimes lastLinkReceiveTimes();
// Display diagnostics only. Count distinct fresh peers, not aggregate frame traffic.
struct CanDisplayStatus {
  uint8_t fresh;
  uint32_t commandAgeMs; // UINT32_MAX until a valid command addressed to this board
  bool invalid = false;  // Relevant frames arrived but failed validation.
};
CanDisplayStatus canDisplayStatus();
struct LinkFrameCounts {
  uint32_t leftRx, rightRx, parentRx;
  uint32_t stateTx, leftTx, rightTx;
};
LinkFrameCounts linkFrameCounts();

// 最新链路测量供显示和无新输出时的日志使用。控制器使用冻结的 AircraftPeerState。
// 各机姿态角，单位 rad，顺序滚转/俯仰/偏航。
extern float att_B[3], att_C[3], att_D[3], att_E[3], att_F[3], att_G[3];
// 滤波后的机体系角速度 p、q、r，单位 rad/s。
extern float ang_vel_B[3], ang_vel_C[3], ang_vel_D[3], ang_vel_E[3], ang_vel_F[3], ang_vel_G[3];
