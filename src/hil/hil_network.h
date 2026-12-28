// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// PC 192.168.10.1 的 14550 端口负责锁步，14552 仅允许手动停止当前会话。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "hil/hil_protocol.h"
struct HilPeer {uint8_t ip[4]{};uint16_t port=0;};
struct HilNetStatus {bool ready=false,linkUp=false,frameReady=false,stopPort=false;uint32_t rx=0,tx=0,reject=0,sendErrors=0,queueDrops=0;uint8_t mac[6]{};};
void hilNetInit(uint8_t node);
HilNetStatus hilNetPoll(Hil::Frame&);
bool hilNetSend(const Hil::Frame&,bool stopPort=false);
const HilNetStatus&hilNetStatus();
