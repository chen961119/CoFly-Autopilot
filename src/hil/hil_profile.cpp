// [HIL CFG 2026-10-28 v2.0] 配置阶段显式参数读写/EEPROM机号保存；会话期冻结配置和OLED。Firmware=0x26102802；2ms/10ms与控制核心不变。
// [CoFly HIL 2026-10-27 v1.0] 新飞行基线：528c840b04296e903bf9f42cbf5d01fbae19a33c
// 职责与边界：挂载 SD 只读加载新参数表/按名称索引及原迁移读取策略，禁止 EEPROM/SD 回写和原保存命令轮询。HIL NODE 仅在网络启动前覆盖 RAM 身份，不持久化。
// CoFly HIL NEW | 2026-10-21 v1.0
// CoFly HIL N06/N17/N18 | Calls the SAME shared loader with no writeback; no original parameter poll.
#include "config/hil_config.h"
#if COFLY_BUILD_HIL
#include "hil/hil_profile.h"
#include "hil/hil_output.h"
#include "parameters/control_parameters.h"
#include "hil/hil_protocol.h"
#include "parameters/parameter_registry.h"
#include "config/aircraft_config.h"
#include "interaircraft_comm/interaircraft_comm.h"
#include <SD.h>
#include <string.h>
namespace {HilParameterInitReport report;bool explicitIdentity=false;}
void hilLoadReadOnlyProfile(){
  const bool sd=SD.begin(BUILTIN_SDCARD); // Mount only: original Logger is NOT initialized.
  initializeHilParameterProfile(sd,report);
  commandLinkDebugSetting()=0;sensorLinkDebugSetting()=0; // Diagnostic-only RAM overlay, reported.
}
bool hilProfileRegistryValid(){return report.registryValid;}
bool hilProfileReady(){uint16_t a[5],b[5],c[5];return report.registryValid&&aircraftConfigurationValid()&&hilPwmContract(a,b,c);}
bool hilSetExplicitRamIdentity(unsigned id){
  if(!report.registryValid||id<1||id>unsigned(aircraftCount()))return false;
  aircraftIdParameter=int32_t(id);activateAircraftConfiguration();explicitIdentity=true;return hilProfileReady();
}

void hilDescribeProfile(uint8_t p[64]){
  memset(p,0,64);Hil::put32(p,HilConfig::StepUs);Hil::put32(p+4,HilConfig::Schema);Hil::put32(p+8,HilConfig::EpochUs);
  Hil::put32(p+12,aircraftCount());/* reserved at +16, zeroed above */Hil::put32(p+20,HilConfig::Firmware);
  uint32_t flags=(hilProfileReady()?1u:0u)|2u|(report.loadedEEPROM?4u:0u)|(report.loadedSD?8u:0u)|
    (report.needsMigration?16u:0u)|(explicitIdentity?32u:0u);
  Hil::put32(p+24,flags);
  Hil::put32(p+28,uint32_t(aircraftId()));uint16_t low[5]{},high[5]{},locked[5]{};hilPwmContract(low,high,locked);
  for(unsigned i=0;i<5;++i){Hil::put16(p+32+2*i,low[i]);Hil::put16(p+42+2*i,high[i]);Hil::put16(p+52+2*i,locked[i]);}
}
#endif
