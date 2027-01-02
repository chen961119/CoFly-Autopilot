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
#include "parameters/parameter_sync.h"
#include "parameters/parameter_record.h"
#include "hil/hil_virtual_params.h"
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
#if COFLY_AIRCRAFT_COUNT == 3
// SIL processes one TUNE between complete steps. Parameter frames are separate
// from the phase-checked flight mailboxes, just like the dedicated MB12 on board.
static uint32_t changedPeers, transmissions;
static char peerRecord[64];
static bool receiveParameter(const Frame &frame) {
    ParameterSync::Packet packet;
    std::memcpy(&packet, frame.data, sizeof(packet));
    auto &mail = ParameterSync::bus;
    if (!mail.accept(packet) || !mail.take(packet)) return false;
    return ParameterSync::local.receive(packet, [](size_t i, double value) {
        size_t count = 0;
        const auto *table = flightParameterTable(count);
        return i < count && table[i].read() != value && Hil::applySilPeerValue(i, value);
    });
}
#endif
struct Endpoint {
#if COFLY_AIRCRAFT_COUNT == 3
    bool (*parameter)(const Frame &) = receiveParameter;
#endif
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
#if COFLY_AIRCRAFT_COUNT == 3
    if (channel == 5 && f.id == ParameterSync::canBase + aircraftId() &&
        f.length == sizeof(ParameterSync::Packet)) {
        ++transmissions;
        for (unsigned i = 0; i < aircraftCount(); ++i)
            if (peers[i] && peers[i]->parameter(f)) changedPeers |= 1u << i;
        return true;
    }
#endif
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
#if COFLY_AIRCRAFT_COUNT == 3
namespace Hil {
void silFinishTune(const FlightParameter &p, bool changed) {
    auto &mail = ParameterSync::bus;
    CanFdDriver::changedPeers = 0;
    if (changed) ParameterSync::local.queue(p);
    if (!mail.produce()) return;
    CanFdDriver::Frame frame{};
    frame.id = ParameterSync::canBase + aircraftId();
    frame.length = sizeof(mail.tx);
    std::memcpy(frame.data, &mail.tx, frame.length);
    const int n = ParameterRecord::encode(p, p.read(), CanFdDriver::peerRecord, sizeof(CanFdDriver::peerRecord));
    if (n > 0) {
        CanFdDriver::peerRecord[n-1] = 0; // TUNE records omit the file newline.
        CanFdDriver::submit(5, frame);
    }
    mail.pending = false;
}
uint16_t silSelect(const char *command) {
    if (!parametersActive() || (*command != '+' && *command != '-')) return 3;
    size_t count = 0;
    const auto *table = flightParameterTable(count);
    const size_t i = findParameterIndex(table, count, command+1);
    auto &list = ParameterSync::local;
    if (!list.eligible(i)) return 3;
    const bool enable = *command == '+';
    if (enable && !list.selected(i) && list.full()) return 11;
    list.select(i, enable); // A new check already queued one broadcast.
    silFinishTune(table[i], false);
    return 0;
}
}
SIL_API int sil_sync_load(const uint32_t *keys, unsigned size) {
    size_t count = 0;
    const auto *table = flightParameterTable(count);
    auto &list = ParameterSync::local;
    list.begin(table, count);
    if (!list.ready() || size > ParameterSync::capacity) return 0;
    list.restore(keys, size);
    return 1;
}
// Host exports a snapshot only on profile initialization and a successful TUNE.
SIL_API unsigned sil_sync_state(uint8_t *row, char *record, uint32_t *keys) {
    auto &list = ParameterSync::local;
    static_assert(ParameterSync::maskBytes == 129);
    uint32_t names, selected[ParameterSync::capacity];
    list.masks(reinterpret_cast<char *>(row+16), reinterpret_cast<char *>(row+145), names);
    Hil::put32(row, names);
    Hil::put32(row+4, ParameterSync::capacity);
    Hil::put32(row+8, CanFdDriver::transmissions);
    Hil::put32(row+12, CanFdDriver::changedPeers);
    std::memcpy(record, CanFdDriver::peerRecord, 64);
    const size_t n = list.snapshot(selected);
    std::memcpy(keys, selected, n*sizeof(*keys));
    return unsigned(n);
}
#endif

SIL_API void *sil_can_endpoint() { return &CanFdDriver::local; }
SIL_API void sil_can_attach(int id, CanFdDriver::Endpoint *peer) {
    if (id >= 1 && id <= aircraftCount() && id != aircraftId()) CanFdDriver::peers[id-1] = peer;
}
SIL_API uint32_t sil_parameter_revision() {
    return FlightParameter::revision.load(std::memory_order_relaxed);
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
