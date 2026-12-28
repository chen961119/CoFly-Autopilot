// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：每块板的单会话状态机；缓存当前和上一拍完整请求/回复。重复 PREPARE/RUN/TX 只回放应答，不重复推进滤波器、积分或串口写出。失败停止该会话，只有全部节点新 SID/QUIESCE 才能重新开始。超时参数是墙钟 ms。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N16 | Protocol state machine is independent of Ethernet and physical hardware.
#pragma once
#include "hil/hil_serial_hooks.h"
namespace Hil {
class Backend {
public:
  virtual ~Backend()=default;
  virtual void describe(uint8_t helloAck[64])=0;
  virtual uint16_t importChunk(const Decoded&){return 1;}
  virtual uint16_t tune(const Decoded&){return 1;}
  virtual const uint8_t *usbRequest(bool, bool, uint8_t, bool){return nullptr;}
  virtual bool importPending()const{return false;}
  virtual bool canStartSession()const{return true;} // 配置保存屏障；主机纯协议后端默认不受硬件配置影响。
  virtual void beginQuiescence()=0; virtual bool quiescent(uint32_t nowMs)=0;
  virtual void resetControl()=0;
  virtual bool prepare(const State&,uint32_t step,bool first)=0;
  virtual void serviceSerial()=0;
  virtual void armReceive(Action)=0; virtual Evidence transmit(Action)=0;
  virtual bool verifyReceive(Action,uint8_t mask,const uint32_t hashes[2],bool&complete,Evidence&)=0;
  virtual bool run(uint16_t pwm[5])=0;
  virtual uint16_t resultStatus()const{return 0;}
  virtual uint16_t fault()const=0; virtual void stop()=0;
};
enum class Stage:uint8_t {Idle,NeedQuiet,Ready,Prepared,UpArmed,UpVerified,UpSent,
  AComputed,DownArmed,DownVerified,DownSent,Computed,Failed};
class Session {
public:
  explicit Session(Backend &backend,uint8_t node):io(backend),nodeId(node){}
  bool receive(const Frame&request,uint32_t nowMs,Frame&reply);
  bool poll(uint32_t nowMs,Frame&reply);
  void disconnect(); // Retire transport-lost session; a fresh group handshake is required.
  bool active()const{return stage!=Stage::Idle;}
  bool healthy()const{return stage!=Stage::Failed;}
  Stage currentStage()const{return stage;}
  uint32_t sessionId()const{return session;}
  uint32_t nextStep()const{return expected;}
  uint32_t computationCount()const{return computed;}
private:
  struct Cache {bool used=false,ready=false;Message type{};uint8_t action=0;uint32_t step=0;Frame request{},reply{};};
  Backend &io;uint8_t nodeId;Stage stage=Stage::Idle;
  uint32_t session=0,expected=0,current=NoStep,lastActivity=0,armedAt=0,computed=0;
  uint32_t retired[8]{};uint8_t retiredIndex=0;
  // A relay executes PREPARE, six link actions, RUN and COMMIT.
  static constexpr unsigned StepCacheSize=9;
  Cache tuning{};
  Cache setup[2]{},now[StepCacheSize]{},previous[StepCacheSize]{};Cache*pending=nullptr;
  Action pendingAction{};uint8_t pendingMask=0;uint32_t pendingHashes[2]{},pendingStarted=0;
  bool pendingQuiet=false,pendingRun=false;
  Cache*find(Message,uint8_t,uint32_t);Cache*reserve(const Decoded&,const Frame&);
  bool response(Cache&,Message,const uint8_t*,uint16_t,Frame&);
  bool fail(Error,uint16_t detail,uint32_t step,Frame&);
  void retire();void clearCaches();
};
}
