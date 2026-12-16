// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：Teensy 4.1 原生以太网 UDP 边界，保留 QNEthernet 0.32.0。ID 1 至 N → 192.168.10.(9+ID):14551，只接收 PC 192.168.10.1:14550。网络等待使用真实墙钟；不读传感器、不控制执行器。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N14 | Adapted from read-only donor src/hil_network.cpp; QNEthernet 0.32.0.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_network.h"
#include "hil/hil_network_identity.h"
#include <Arduino.h>
#include <QNEthernet.h>
#include <string.h>
using namespace qindesign::network;
namespace {
EthernetUDP socket;HilNetStatus status;uint32_t lastInit=0;uint8_t nodeId=0;
IPAddress address(const uint8_t*p){return IPAddress(p[0],p[1],p[2],p[3]);}
void drainPacket(){uint8_t discard[64];while(socket.available()>0)if(socket.read(discard,sizeof(discard))<=0)break;}
bool samePeer(const HilPeer&a,const HilPeer&b){return a.port==b.port&&memcmp(a.ip,b.ip,4)==0;}
void initialize(){
  lastInit=millis();socket.stop();socket.setReceiveQueueCapacity(8);
  // [HIL NET 2026-10-28 v2.1] 实测B/C同时联网争用同一MAC；仅覆盖本次驱动运行地址。
  // 必须先设置各机号独立MAC再begin，不依赖两块板可能重复的出厂地址。
  uint8_t boardIp[4]{},boardMac[6]{};
  status.ready=false;
  if(!hilBoardNetworkIdentity(nodeId,boardIp,boardMac))return;
  Ethernet.setMACAddress(boardMac);
  status.ready=Ethernet.begin(address(boardIp),address(HilConfig::Netmask),IPAddress(0,0,0,0));
  if(status.ready)status.ready=socket.begin(HilConfig::BoardPort)!=0;
  Ethernet.macAddress(status.mac);
  // 驱动若未真正采用指定地址则停止监听，不能以ready伪装MAC冲突已解决。
  if(memcmp(status.mac,boardMac,6)){status.ready=false;socket.stop();}
}
}
void hilNetInit(uint8_t node){nodeId=node;status=HilNetStatus{};initialize();}
HilNetStatus hilNetPoll(Hil::Frame&frame){
  frame.length=0;status.frameReady=false;Ethernet.loop();
  if(!status.ready&&uint32_t(millis()-lastInit)>=5000)initialize();
  status.linkUp=status.ready&&Ethernet.linkState();if(!status.linkUp)return status;
  status.queueDrops=socket.droppedReceiveCount();const int length=socket.parsePacket();if(length<0)return status;++status.rx;
  HilPeer from,pc;const IPAddress sender=socket.remoteIP();for(unsigned i=0;i<4;++i){from.ip[i]=sender[i];pc.ip[i]=HilConfig::PcIp[i];}
  from.port=socket.remotePort();pc.port=HilConfig::PcPort;
  if(!samePeer(from,pc)||length<int(Hil::HeaderBytes+2)||length>int(Hil::MaxFrame)){++status.reject;drainPacket();return status;}
  const int actual=socket.read(frame.bytes,length);
  if(actual!=length||socket.available()>0){++status.reject;drainPacket();return status;}
  frame.length=uint16_t(actual);status.frameReady=true;return status;
}
bool hilNetSend(const Hil::Frame&frame){
  if(!status.ready||!Ethernet.linkState()||!frame.length||frame.length>Hil::MaxFrame||
    !socket.send(address(HilConfig::PcIp),HilConfig::PcPort,frame.bytes,frame.length)){++status.sendErrors;return false;}
  ++status.tx;return true;
}
const HilNetStatus&hilNetStatus(){return status;}
#endif
