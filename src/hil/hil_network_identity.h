// Each active node has one locally administered MAC and one IP.
#pragma once
#include "config/aircraft_config.h"
inline bool hilBoardNetworkIdentity(uint8_t node, uint8_t ip[4], uint8_t mac[6]) {
  if (node < 1 || node > aircraftCount() || !ip || !mac) return false;
  ip[0]=192;ip[1]=168;ip[2]=10;ip[3]=uint8_t(9+node);
  const uint8_t prefix[5]={0x02,0x43,0x46,0x48,0x03};
  for(unsigned i=0;i<5;++i)mac[i]=prefix[i];
  mac[5]=node;
  return true;
}
