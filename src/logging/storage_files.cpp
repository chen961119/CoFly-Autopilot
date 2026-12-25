#include "config/hil_config.h"
#if !COFLY_BUILD_HIL
#include "logging/flight_storage.h"
#include "ground_station_service/sd_file_service.h"
#include "system/device_reboot.h"
#include "system/flight_tasks.h"
#include "telemetry/parameter_channel.h"
#include <string.h>

// Only Storage services this mailbox, independent of parameter traffic.
void serviceStorageFiles() {
  static char reply[SD_FILE_RESPONSE_SIZE];
  static uint32_t lastEpoch = 0;
  const bool pending = !usbFiles.replySize.load() && usbFiles.commandReady.load() && !deviceRebootPending();
  const uint32_t origin = pending ? usbFiles.commandEpoch : usbFiles.epoch.load();
  pollSdFileService((origin & 1u) && origin == lastEpoch);
  lastEpoch = origin;
  if (!pending) return;

  handleSdFileCommand(usbFiles.command, reply, sizeof(reply));
  usbFiles.commandReady.store(false);
  if (origin == usbFiles.epoch.load()) {
    usbFiles.reply = reply;
    usbFiles.replyEpoch = origin;
    usbFiles.replySize.store(strlen(reply));
  } else {
    // A completed old OPEN must not leave a file session attached to the new client.
    pollSdFileService(false);
  }
  notifyTelemetryTask();
}
#endif
