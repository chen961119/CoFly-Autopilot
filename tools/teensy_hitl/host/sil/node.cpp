// Each loaded module owns a single firmware instance, including static controller state.
#include <Arduino.h>
#include "hil/hil_profile.h"
#include "hil/hil_firmware_backend.h"
#include "hil/hil_serial_phase.h"
#include "config/aircraft_config.h"
#include "interface/human_interface.h"
#include "parameters/parameter_registry.h"
#include "parameters/parameter_sd.h"
#include "system/flight_clock.h"
#include "radio_comm/radio_comm.h"
#include <optional>

namespace {
HilFirmwareBackend backend;
std::optional<Hil::Session> session;
}

void displayFlightModeIndicators(FlightMode){}
bool queueDiagnosticOutput(const char*,size_t){return false;}
// SIL takes input from simulated frames and uses only session-local parameters.
bool readTuningChannel(unsigned, float&){return false;}
bool saveParameterValue(const char*, double){return false;}
int32_t ParameterSD::saveEnabled = 0;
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

#define SIL_API extern "C" __declspec(dllexport)
SIL_API int sil_init(int id,int count){
    if(session || count!=aircraftCount() || id<1 || id>count)return 0;
    hilLoadReadOnlyProfile();
    if(!hilSetExplicitRamIdentity(id))return 0;
    hilBeginPhysicalSerial();
    session.emplace(backend,uint8_t(id));
    return aircraftId();
}
SIL_API Stream *sil_port(int side){return side==0?&Serial3:&Serial5;}
SIL_API void sil_link(int side,Stream *peer){sil_port(side)->peer=peer;}
SIL_API uint32_t sil_mixer_time_us(){return uint32_t(current_time);}
SIL_API uint32_t sil_cycles(){return session->computationCount();}

// No request means poll a deferred QUIESCE, VERIFY or RUN.
SIL_API int sil_exchange(const uint8_t *bytes,unsigned len,uint32_t stamp,uint8_t *output){
    if(!session || len>Hil::MaxFrame)return -1;
    Hil::Frame request,reply;
    if(len){
        memcpy(request.bytes,bytes,len);
        request.length=uint16_t(len);
        if(!session->receive(request,stamp,reply) && !session->poll(stamp,reply))return 0;
    }else if(!session->poll(stamp,reply))return 0;
    memcpy(output,reply.bytes,reply.length);
    return reply.length;
}
