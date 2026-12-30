// Each loaded module owns a single firmware instance, including static controller state.
#include <Arduino.h>
#include "hil/hil_profile.h"
#include "hil/hil_log_reply.h"
#include "hil/hil_output.h"
#include "sensors/sensor_processing.h"
#include "hil/hil_firmware_backend.h"
#include "hil/hil_can_phase.h"
#include "config/aircraft_config.h"
#include "parameters/parameter_registry.h"
#include "storage/parameter_sd.h"
#include "system/flight_clock.h"
#include "radio/radio_comm.h"
#include "mixer/ibs_master_mixer.h"
#include <optional>

namespace {
HilFirmwareBackend backend;
std::optional<Hil::Session> session;
}

bool queueUsbDiagnosticOutput(const char*,size_t){return false;}
// SIL takes input from simulated frames and uses only session-local parameters.
bool isFlightLocked(){return hilVirtualOutputLocked();}
bool rotateSensorValid(){return false;}
AirspeedDiagnostics airspeedDiagnostics(){return {};}
int32_t ParameterSD::saveEnabled = 1; // Match the default flight EEPROM profile.
bool hilParameterStartReady(){return hilProfileReady();}
bool initializeHilParameterProfile(bool, HilParameterInitReport& report){
    // No persistent medium. Use the executable's initialized values; [13] goes
    // through the same checked virtual file transfer as a hardware session.
    size_t count=0;
    const auto *table=flightParameterTable(count);
    report={};
    if(!table || !count || count>PARAMETER_COUNT_LIMIT)return false;
    for(size_t i=0;i<count;i++)
        if(!validParameterValue(table[i],table[i].read()))return false;
    report.registryValid=true;
    return true;
}

#include <cstdio>
#define SIL_API extern "C" __declspec(dllexport)
// Generated together with the SIL library. No second list of tuning ranges in the UI.
SIL_API int sil_descriptor(unsigned index,char *out,unsigned capacity){
    size_t count=0;
    const auto *table=flightParameterTable(count);
    if(index>=count)return 0;
    const auto &p=table[index];
    return std::snprintf(out,capacity,"%s\t%s\t%.17g\t%.17g\t%s\t%s\n",
                         p.name,p.type(),p.minimum,p.maximum,p.group,p.description);
}
// Local comparative trials only. Never change the SD/USB parameter schema.
SIL_API int sil_ibs_trial(float common,float opposing,int localDamping){
    if(session || aircraftCount()!=3 || !(common>=0 && common<=1 && opposing>=0 && opposing<=1)
       || (localDamping!=0 && localDamping!=1))return 0;
    ibsAllocationSettings={localDamping==0,true,common,opposing};
    return 1;
}
SIL_API int sil_init(int id,int count){
    if(session || count!=aircraftCount() || id<1 || id>count)return 0;
    hilLoadReadOnlyProfile();
    if(!hilSetExplicitRamIdentity(id))return 0;
    hilBeginPhysicalCan();
    session.emplace(backend,uint8_t(id));
    return aircraftId();
}
// All DLL instances share the same virtual CAN bus. Each node owns its
// receive filters and latest-frame mailboxes, as on FlexCAN3.
namespace CanFdDriver {
struct Endpoint {
    uint16_t filters[rxCount]{};
    Frame inbox[rxCount]{};
};
static Endpoint local;
static Endpoint *peers[7]{};
bool begin(const uint16_t (&ids)[rxCount], bool) {
    std::memcpy(local.filters, ids, sizeof(ids));
    return true;
}
bool pendingRx() {
    for (const auto &f : local.inbox) if (f.id) return true;
    return false;
}
bool idle() { return !pendingRx(); }
void resume() {}
bool take(unsigned mb, Frame &f) {
    if (!local.inbox[mb].id) return false;
    f = local.inbox[mb];
    local.inbox[mb] = {};
    return true;
}
bool submit(unsigned channel, const Frame &f) {
    if (channel >= txCount || (f.length != 24 && f.length != 32)) return false;
    bool delivered = false;
    for (auto *peer : peers) {
        if (!peer) continue;
        for (unsigned mb = 0; mb < rxCount; ++mb) {
            if (peer->filters[mb] != f.id) continue;
            if (peer->inbox[mb].id) return false;
            peer->inbox[mb] = f;
            delivered = true;
        }
    }
    return delivered;
}
}
SIL_API void *sil_can_endpoint() { return &CanFdDriver::local; }
SIL_API void sil_can_attach(int id, CanFdDriver::Endpoint *peer) {
    if (id >= 1 && id <= aircraftCount() && id != aircraftId()) CanFdDriver::peers[id-1] = peer;
}
SIL_API uint32_t sil_mixer_time_us(){return uint32_t(current_time);}
SIL_API uint32_t sil_cycles(){return session->computationCount();}

// No request means poll a deferred QUIESCE, VERIFY or RUN.
SIL_API int sil_exchange_v3(const uint8_t *bytes,unsigned len,uint32_t stamp,uint8_t *output,unsigned capacity){
    if(!session || len>Hil::MaxFrame)return -1;
    Hil::Frame request,reply;
    if(len){
        memcpy(request.bytes,bytes,len);
        request.length=uint16_t(len);
        if(!session->receive(request,stamp,reply) && !session->poll(stamp,reply))return 0;
    }else if(!session->poll(stamp,reply))return 0;
    auto packet=Hil::withFlightLog(reply);
    if(packet.length>capacity)return -1;
    memcpy(output,packet.bytes,packet.length);
    return int(packet.length);
}
