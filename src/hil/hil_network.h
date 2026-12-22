// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：Teensy 4.1 原生以太网 UDP 边界，保留 QNEthernet 0.32.0。ID1/2/3→192.168.10.10/11/12:14551，只接收 PC 192.168.10.1:14550。网络等待使用真实墙钟；不读传感器、不控制执行器。
// CoFly HIL NEW | 2026-10-21 v1.0
#pragma once
#include "hil/hil_protocol.h"
struct HilPeer {uint8_t ip[4]{};uint16_t port=0;};
struct HilNetStatus {bool ready=false,linkUp=false,frameReady=false;uint32_t rx=0,tx=0,reject=0,sendErrors=0,queueDrops=0;uint8_t mac[6]{};};
void hilNetInit(uint8_t node);
HilNetStatus hilNetPoll(Hil::Frame&);
bool hilNetSend(const Hil::Frame&);
const HilNetStatus&hilNetStatus();
