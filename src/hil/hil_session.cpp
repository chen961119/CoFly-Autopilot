// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：每块板的单会话状态机；缓存当前和上一拍完整请求/回复。重复 PREPARE/RUN/TX 只回放应答，不重复推进滤波器、积分或串口写出。失败停止该会话，只有全部节点新 SID/QUIESCE 才能重新开始。超时参数是墙钟 ms。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N16 | Replaces single-board business logic, retaining donor session/cache principles.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_session.h"
#include <string.h>
#include "hil/hil_topology.h"
namespace Hil {
namespace {
bool errorFrame(Frame&out,uint8_t node,uint32_t session,uint32_t step,Error error,uint16_t detail,Stage stage){
  uint8_t p[8]{};put16(p,uint16_t(error));put16(p+2,detail);p[4]=uint8_t(stage);p[5]=node;
  return encode(out,Message::Error,node,0,session,step,p,8);
}
}
void Session::clearCaches(){tuning=Cache{};for(auto&c:setup)c=Cache{};for(auto&c:now)c=Cache{};for(auto&c:previous)c=Cache{};pending=nullptr;pendingQuiet=pendingRun=false;}
void Session::retire(){if(session){retired[retiredIndex]=session;retiredIndex=uint8_t((retiredIndex+1)%8);}}
void Session::disconnect(){io.stop();retire();session=0;stage=Stage::Idle;pending=nullptr;pendingQuiet=pendingRun=false;}
Session::Cache*Session::find(Message type,uint8_t action,uint32_t step){
  Cache*banks[3]={setup,now,previous};for(auto*bank:banks){
    unsigned n=bank==setup?2:StepCacheSize;for(unsigned i=0;i<n;++i)if(bank[i].used&&bank[i].type==type&&bank[i].action==action&&bank[i].step==step)return bank+i;
  }return nullptr;
}
Session::Cache*Session::reserve(const Decoded&d,const Frame&request){
  Cache*bank=(d.type==Message::Hello||d.type==Message::Quiesce)?setup:now;unsigned n=bank==setup?2:StepCacheSize;
  for(unsigned i=0;i<n;++i)if(!bank[i].used){auto&c=bank[i];c=Cache{};c.used=true;c.type=d.type;
    c.action=d.type==Message::Phase&&d.length?d.payload[0]:0;c.step=d.step;c.request=request;return &c;}return nullptr;
}
bool Session::response(Cache&c,Message type,const uint8_t*p,uint16_t n,Frame&out){
  if(!encode(c.reply,type,nodeId,0,session,c.step,p,n))return fail(Error::Contract,n,c.step,out);
  c.ready=true;out=c.reply;return true;
}
bool Session::fail(Error error,uint16_t detail,uint32_t step,Frame&out){
  io.stop();errorFrame(out,nodeId,session,step,error,detail,stage);stage=Stage::Failed;
  if(pending){pending->reply=out;pending->ready=true;pending=nullptr;}return true;
}
bool Session::receive(const Frame&request,uint32_t stamp,Frame&out){
  Decoded d;if(!decode(request,d)||d.source!=0||d.destination!=nodeId||!d.session)return false;
  if(d.type==Message::Abort){
    if(d.length||d.step!=NoStep)return false;
    bool known=d.session==session;for(uint32_t old:retired)known=known||old==d.session;
    if(!known)return false;
    if(d.session==session){io.stop();retire();stage=Stage::Idle;session=0;pending=nullptr;}
    return encode(out,Message::Aborted,nodeId,0,d.session,NoStep,nullptr,0);
  }
  const uint8_t action=d.type==Message::Phase&&d.length?d.payload[0]:0;
  if(d.session==session&&stage==Stage::Failed&&d.type==Message::Hello)
    return errorFrame(out,nodeId,d.session,d.step,Error::Busy,0,stage);
  if(d.session==session){
    if(Cache*c=find(d.type,action,d.step)){
      lastActivity=stamp;
      if(c->request.length!=request.length||memcmp(c->request.bytes,request.bytes,request.length))return fail(Error::Conflict,action,d.step,out);
      if(c->ready){out=c->reply;return true;}return false;
    }
  }
  if(d.type==Message::Hello){
    if(d.step!=NoStep||d.length!=16||u32(d.payload)!=HilConfig::StepUs||u32(d.payload+4)!=HilConfig::Schema||
       u32(d.payload+8)!=HilConfig::EpochUs||u32(d.payload+12)!=aircraftCount()||nodeId<1||nodeId>aircraftCount())
      return errorFrame(out,nodeId,d.session,d.step,Error::Contract,0,stage);
    for(uint32_t old:retired)if(old==d.session)return errorFrame(out,nodeId,d.session,d.step,Error::Session,1,stage);
    if(stage!=Stage::Idle)return errorFrame(out,nodeId,d.session,d.step,Error::Busy,0,stage);
    if(!io.canStartSession())return errorFrame(out,nodeId,d.session,d.step,Error::Busy,2,stage);
    clearCaches();session=d.session;expected=0;current=NoStep;computed=0;lastActivity=stamp;stage=Stage::NeedQuiet;
    uint8_t ack[64]{};io.describe(ack);Cache*c=reserve(d,request);
    if(!c)return fail(Error::CacheFull,0,d.step,out);return response(*c,Message::HelloAck,ack,64,out);
  }
  if(d.session!=session||stage==Stage::Idle)return errorFrame(out,nodeId,d.session,d.step,Error::Session,0,stage);
  lastActivity=stamp;
  if(stage==Stage::Failed)return errorFrame(out,nodeId,session,d.step,Error::Order,0,stage);
  // 分片用文件偏移作序号，不占用控制拍缓存。进入静默阶段后忽略迟到的分片。
  if(d.type==Message::ParamChunk){
    if(stage!=Stage::NeedQuiet||pending)return false;
    if(d.length!=MaxPayload)return fail(Error::Contract,d.length,d.step,out);
    const uint16_t reason=io.importChunk(d);
    if(reason)return fail(Error::Profile,reason,d.step,out);
    uint8_t ack[64]{};io.describe(ack);
    return encode(out,Message::ParamAck,nodeId,0,session,d.step,ack,sizeof(ack));
  }
  // 只允许在两个完整控制拍之间改一个参数。重传只返回原答复。
  if(d.type==Message::Tune){
    if(tuning.ready && tuning.step==d.step){
      if(request.length!=tuning.request.length ||
         memcmp(request.bytes,tuning.request.bytes,request.length))return false;
      out=tuning.reply;
      return true;
    }
    if(stage!=Stage::Ready || pending || d.step!=expected || d.length!=64)return false;
    tuning.step=d.step;
    tuning.request=request;
    uint8_t ack[68]{};
    put16(ack,io.tune(d));
    io.describe(ack+4);
    return response(tuning,Message::Tuned,ack,sizeof(ack),out);
  }
  if(pending)return fail(Error::Order,action,d.step,out);
  if(d.type==Message::Prepare&&stage==Stage::Ready&&d.step==expected&&current!=expected){
    for(unsigned i=0;i<StepCacheSize;++i){previous[i]=now[i];now[i]=Cache{};}current=expected;
  }
  Cache*c=reserve(d,request);if(!c)return fail(Error::CacheFull,0,d.step,out);
  auto deny=[&](Error e,uint16_t detail=0){bool ready=fail(e,detail,d.step,out);c->reply=out;c->ready=true;return ready;};
  if(d.type==Message::Quiesce){
    if(d.length||d.step!=NoStep||stage!=Stage::NeedQuiet||io.importPending())return deny(Error::Order);
    pending=c;pendingQuiet=true;pendingStarted=stamp;io.beginQuiescence();return false;
  }
  if(d.step!=expected||d.step==NoStep)return deny(Error::Order);
  if(d.type==Message::Prepare){
    if(stage!=Stage::Ready)return deny(Error::Order);State input;
    if(!decodeState(d.payload,d.length,input))return deny(Error::Input);
    // [HIL DEBUG FIX01 2026-10-21 v1.1] Preserve UART cause when PREPARE rejects stale bytes.
    if(!io.prepare(input,d.step,d.step==0))return deny(io.fault()?Error::Serial:Error::Input,io.fault());
    stage=Stage::Prepared;uint8_t p[4]{};put32(p,fingerprint(d.payload,d.length));
    return response(*c,Message::Prepared,p,4,out);
  }
  const uint8_t childMask=children(nodeId);
  const bool root=nodeId==1;
  if(d.type==Message::Run){
    const Stage beforeRun=root ? (childMask ? Stage::UpVerified : Stage::Prepared)
                               : (childMask ? Stage::DownSent : Stage::DownVerified);
    if(d.length||stage!=beforeRun)return deny(Error::Order);
    // Grant exactly one deferred RUN. Computation happens in poll(), not in the decoder callback.
    pending=c;pendingRun=true;pendingQuiet=false;pendingStarted=stamp;return false;
  }
  if(d.type==Message::Commit){
    const Stage beforeCommit=root ? (childMask ? Stage::DownSent : Stage::AComputed) : Stage::Computed;
    if(stage!=beforeCommit)return deny(Error::Order);
    const uint8_t *record=nullptr;
    if(d.length){
      // The request and reply are cached with this step. A duplicate COMMIT
      // never consumes a second USB edit. Log steps retain the full CSV row.
      if(d.length!=4 || d.payload[0]>aircraftCount() || d.payload[1]>aircraftCount() ||
         (d.payload[0] && d.step%5!=4))return deny(Error::Contract);
      record=io.usbRequest(d.payload[0]==nodeId,d.payload[1]==nodeId,d.payload[2],
                           (d.payload[3]&(1u<<(nodeId-1)))!=0);
    }
    stage=Stage::Ready;++expected;return response(*c,Message::Committed,record,record?64:0,out);
  }
  if(d.type!=Message::Phase||d.length!=16||action<1||action>6||d.payload[2]||d.payload[3]||u32(d.payload+12))return deny(Error::Contract);
  const Action a=Action(action);const bool childLink=a==Action::ArmUp||a==Action::VerifyUp||a==Action::TxDown;
  const uint8_t ownMask=childLink?childMask:(root?0:branch(nodeId));
  if(!ownMask)return deny(Error::Order);
  const uint8_t mask=d.payload[1];const uint32_t hashes[2]={u32(d.payload+4),u32(d.payload+8)};
  if(mask&~ownMask)return deny(Error::Contract);
  const bool verify=a==Action::VerifyUp||a==Action::VerifyDown;
  if(!verify&&(mask||hashes[0]||hashes[1]))return deny(Error::Contract);
  if(verify&&((!(mask&1)&&hashes[0])||(!(mask&2)&&hashes[1])))return deny(Error::Contract);
  if(a==Action::ArmUp||a==Action::ArmDown){
    if((a==Action::ArmUp&&stage!=Stage::Prepared)||
       (a==Action::ArmDown&&(nodeId==1||stage!=Stage::UpSent)))return deny(Error::Order);
    io.armReceive(a);if(io.fault())return deny(Error::Serial,io.fault());armedAt=stamp;
    stage=a==Action::ArmUp?Stage::UpArmed:Stage::DownArmed;
    uint8_t ack[36]{};encodeEvidence(ack,a,Evidence{});return response(*c,Message::PhaseAck,ack,36,out);
  }
  if(a==Action::TxUp||a==Action::TxDown){
    if((a==Action::TxUp&&(stage!=(childMask?Stage::UpVerified:Stage::Prepared)))||
       (a==Action::TxDown&&(stage!=(root?Stage::AComputed:Stage::DownVerified))))return deny(Error::Order);
    Evidence e=io.transmit(a);if(e.fault!=SerialFault::None||io.fault()||e.doneMask!=ownMask)return deny(Error::Serial,uint16_t(e.fault));
    stage=a==Action::TxUp?Stage::UpSent:Stage::DownSent;
    uint8_t ack[36]{};encodeEvidence(ack,a,e);return response(*c,Message::PhaseAck,ack,36,out);
  }
  if((a==Action::VerifyUp&&stage!=Stage::UpArmed)||
     (a==Action::VerifyDown&&(nodeId==1||stage!=Stage::DownArmed)))return deny(Error::Order);
  pending=c;pendingQuiet=false;pendingAction=a;pendingMask=mask;
  pendingHashes[0]=hashes[0];pendingHashes[1]=hashes[1];pendingStarted=stamp;return false;
}
bool Session::poll(uint32_t stamp,Frame&out){
  if(stage==Stage::Idle||stage==Stage::Failed)return false;
  io.serviceSerial();
  // A new group first drains the OLD UART/fault state; it is cleared only by resetControl().
  if(stage!=Stage::NeedQuiet&&!pendingQuiet&&io.fault())return fail(Error::Serial,io.fault(),current,out);
  if(uint32_t(stamp-lastActivity)>HilConfig::IdleTimeoutMs)return fail(Error::Timeout,0,current,out);
  if(!pending){
    if((stage==Stage::UpArmed||stage==Stage::DownArmed)&&uint32_t(stamp-armedAt)>HilConfig::OperationTimeoutMs)
      return fail(Error::Timeout,1,current,out);
    return false;
  }
  if(uint32_t(stamp-pendingStarted)>HilConfig::OperationTimeoutMs)return fail(Error::Timeout,2,pending->step,out);
  if(pendingRun){
    uint16_t pwm[5]{};if(!io.run(pwm))return fail(Error::Control,io.fault(),current,out);
    ++computed;stage=nodeId==1?Stage::AComputed:Stage::Computed;uint8_t result[12]{};
    for(unsigned i=0;i<5;++i)put16(result+2*i,pwm[i]);put16(result+10,io.resultStatus());
    Cache*c=pending;pending=nullptr;pendingRun=false;return response(*c,Message::Result,result,12,out);
  }
  if(pendingQuiet){
    if(!io.quiescent(stamp))return false;
    io.resetControl();if(io.fault())return fail(Error::Serial,io.fault(),NoStep,out);
    Cache*c=pending;pending=nullptr;pendingQuiet=false;stage=Stage::Ready;uint8_t ack[4]{};put32(ack,HilConfig::EpochUs);
    return response(*c,Message::Quiesced,ack,4,out);
  }
  Evidence e;bool complete=false;
  if(!io.verifyReceive(pendingAction,pendingMask,pendingHashes,complete,e))return fail(Error::Serial,uint16_t(e.fault),current,out);
  if(!complete)return false;
  if(e.fault!=SerialFault::None||e.rxMask!=pendingMask)return fail(Error::Serial,uint16_t(SerialFault::Evidence),current,out);
  Cache*c=pending;pending=nullptr;stage=pendingAction==Action::VerifyUp?Stage::UpVerified:Stage::DownVerified;
  uint8_t ack[36]{};encodeEvidence(ack,pendingAction,e);return response(*c,Message::PhaseAck,ack,36,out);
}
}
#endif
