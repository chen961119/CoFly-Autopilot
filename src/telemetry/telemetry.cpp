#include "telemetry/telemetry.h"
#include "config/serial_config.h"
#include "ground_station_service/ground_station_service.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"
#include "system/flight_tasks.h"
#include "system/frame_rx.h"
#include "logging/flight_storage.h"
#include "telemetry/parameter_channel.h"
#include <stdio.h>
#include <initializer_list>
#include <string.h>

#if !COFLY_BUILD_HIL
ParameterChannel usbParameters, x6Parameters, usbFiles;

namespace {
uint8_t transmitBuffer[1024];

struct Schedule {
  uint32_t next = 0;
  bool due(uint32_t now, uint32_t period, uint32_t &skipped) {
    if (int32_t(now - next) < 0) return false;
    // Preserve phase, but never catch up by sending stale samples.
    const uint32_t missed = (now - next) / period;
    skipped += missed;
    next += (missed + 1) * period;
    return true;
  }
};

class Link {
public:
  Link(Stream &port, ParameterChannel &channel, bool usb)
      : port(port), channel(channel), usb(usb) {}

  void poll(uint32_t session, bool ready, uint32_t now);
  void diagnostic(const char *text, size_t length);
  uint32_t delayMs(uint32_t now) const;

private:
  Stream &port;
  ParameterChannel &channel;
  const bool usb;
  uint32_t epoch = 0;
  int txCapacity = 0;
  char input[ParameterChannel::capacity]{};
  size_t used = 0;
  bool overflow = false, complete = false;
  uint32_t inputEpoch = 0, pingId = 0;

  // Hold one whole frame through partial writes. Parameter replies remain
  // in their owner's storage and are released only at a frame boundary.
  char frame[1536]{};
  const char *tx = nullptr;
  size_t length = 0, offset = 0;
  ParameterChannel *borrowed = nullptr;
  bool idle = false;
  Schedule heartbeat, data, config, quality;
  uint32_t sequence = 0, skipped = 0, stalls = 0, lastProgress = 0, slowUntil = 0;
  bool slow = false, stalled = false;

  void receive(uint32_t now);
  bool ping(uint32_t now);
  void selectFrame(uint32_t now);
  void send(uint32_t now);
  void throttle(uint32_t now) { slow = true; slowUntil = now + 5000; }
  void releaseReply(ParameterChannel &source) {
    source.replySize.store(0);
    if (&source == &usbFiles) wakeStorage();
    else notifyParameterTask();
  }
  void start(const char *text, size_t size, ParameterChannel *loan = nullptr) {
    tx = text;
    length = size;
    offset = 0;
    borrowed = loan;
  }
};

Link usbLink(USBSerial, usbParameters, true);
Link x6Link(TelemetrySerial, x6Parameters, false);
uint32_t observedUsb = 0;
bool usbOnline = false;

// A small independent round trip can be serviced even during PARAM READ.
// Only the exact, read-only "GCS PING <nonzero-id> <0|1>" form is intercepted.
bool Link::ping(uint32_t now) {
  if (overflow || strncmp(input, "GCS PING ", 9)) return false;
  const char *p = input + 9;
  uint32_t id = 0;
  while (*p >= '0' && *p <= '9') {
    unsigned digit = *p++ - '0';
    if (id > (UINT32_MAX - digit) / 10) return false;
    id = id * 10 + digit;
  }
  if (!id || *p++ != ' ' || (*p != '0' && *p != '1') || p[1]) return false;
  // PING only controls the originating session. Never echo it to a new client.
  if (inputEpoch == epoch) {
    pingId = id;
    if (*p == '1') throttle(now);
  }
  return true;
}

void Link::receive(uint32_t now) {
  if (!complete) {
    complete = FrameRx::takeLine(usb, input, used, overflow, inputEpoch);
    if (!usb) inputEpoch = epoch;
  }
  if (!complete) return;
  if (!ping(now)) {
    const bool file = usb && !overflow && (!strncmp(input, "SD ", 3) || !strncmp(input, "SD\t", 3));
    auto &owner = file ? usbFiles : channel;
    if (owner.commandReady.load()) return; // retain this complete command
    memcpy(owner.command, input, used + 1);
    owner.commandEpoch = inputEpoch;
    owner.overflow = overflow;
    owner.commandReady.store(true);
    if (file) wakeStorage();
    else notifyParameterTask();
  }
  used = 0;
  overflow = complete = false;
}

void Link::selectFrame(uint32_t now) {
  auto &source = usb && usbFiles.replySize.load() ? usbFiles : channel;
  const size_t reply = source.replySize.load();
  if (reply && source.replyEpoch != epoch) {
    releaseReply(source);
    return;
  }
  const bool reboot = deviceRebootPending();
  if (reboot) {
    if (reply) start(source.reply, reply, &source);
    return;
  }

  if (heartbeat.due(now, 1000, skipped)) {
    snprintf(frame, sizeof(frame), "@COFLY\t0\tHEARTBEAT\tms=%lu\n", (unsigned long)now);
  } else if (data.due(now, 200, skipped)) {
    formatGroundData(0, frame, sizeof(frame));
  } else if (pingId) {
    snprintf(frame, sizeof(frame), "@COFLY\t%lu\tPING\tms=%lu\n",
             (unsigned long)pingId, (unsigned long)now);
    pingId = 0;
    start(frame, strlen(frame));
    return;
  } else if (quality.due(now, 1000, skipped)) {
    snprintf(frame, sizeof(frame),
             "@COFLY\t0\tLINK\tms=%lu\tconfig_hz=%u\tstalls=%lu\tskipped=%lu\n",
             (unsigned long)now, slow ? 1u : 2u, (unsigned long)stalls, (unsigned long)skipped);
  } else if (config.due(now, slow ? 1000 : 500, skipped)) {
    formatGroundConfiguration(0, frame, sizeof(frame));
  } else {
    if (reply) start(source.reply, reply, &source);
    return;
  }

  // Sequence only frames actually selected, so reducing CONFIG rate never
  // counts as packet loss. Request replies retain their original request IDs.
  const size_t n = strlen(frame);
  if (!n || frame[n - 1] != '\n' || n + 16 >= sizeof(frame) ||
      !strncmp(frame, "@COFLY\t0\tERROR\t", 15)) {
    ++skipped;
    return;
  }
  snprintf(frame + n - 1, sizeof(frame) - n + 1, "\tseq=%lu\n", (unsigned long)sequence++);
  start(frame, strlen(frame));
}

void Link::send(uint32_t now) {
  if (!tx) return;
  int space = port.availableForWrite();
  // Keep at most ~22 ms of X6 data in the UART at 57600. Otherwise a long
  // parameter list could fill the extended TX ring ahead of live frames.
  if (!usb && txCapacity > 128) space -= txCapacity - 128;
  if (space > 0) {
    const size_t budget = usb && borrowed && length > 1536 ? 2048 : 64;
    size_t n = length - offset;
    if (n > budget) n = budget;
    if (n > size_t(space)) n = space;
    size_t written = port.write(reinterpret_cast<const uint8_t *>(tx + offset), n);
    if (written) {
      lastProgress = now;
      stalled = false;
      offset += written;
      if (offset == length) {
        tx = nullptr;
        if (borrowed) releaseReply(*borrowed);
      }
      return;
    }
  }
  if (now - lastProgress >= 100) {
    if (!stalled) ++stalls;
    stalled = true;
    throttle(now);
  }
}

void Link::poll(uint32_t session, bool ready, uint32_t now) {
  idle = false;
  if (session != epoch) {
    // Retain a complete line waiting for its mailbox. Only TX belongs to the old port.
    tx = nullptr;
    borrowed = nullptr;
    slow = stalled = false;
    pingId = sequence = skipped = stalls = 0;
    epoch = session;
    channel.epoch.store(epoch);
    notifyParameterTask();
    if (usb) {
      usbFiles.epoch.store(epoch);
      wakeStorage();
    }
    if (epoch & 1u) {
      txCapacity = port.availableForWrite();
      heartbeat.next = now;
      data.next = now + 20;
      config.next = now + 130;
      quality.next = now + 360;
    }
  }
  if (!(epoch & 1u)) {
    if (channel.replySize.load()) releaseReply(channel);
    if (usb && usbFiles.replySize.load()) releaseReply(usbFiles);
    if (!deviceRebootPending()) receive(now);
    return;
  }
  if (slow && int32_t(now - slowUntil) >= 0) slow = false;
  if (!deviceRebootPending()) receive(now);
  if (!ready) return; // CDC may need 15 ms after DTR before the first reply.
  if (!tx) {
    lastProgress = now;
    selectFrame(now);
    idle = !tx;
  }
  send(now);
}

uint32_t Link::delayMs(uint32_t now) const {
  if (!complete && FrameRx::hasLine(usb)) return 0;
  if (!(epoch & 1u)) return UINT32_MAX;
  // A queued frame can span several writes. Only an active TX needs short retries.
  if (tx) return usb ? 1u : 4u;
  if (pingId || channel.replySize.load() || (usb && usbFiles.replySize.load())) return 0;
  uint32_t wait = UINT32_MAX;
  for (const auto *s : {&heartbeat, &data, &config, &quality}) {
    if (int32_t(now - s->next) >= 0) return 0;
    if (s->next - now < wait) wait = s->next - now;
  }
  return wait;
}

void Link::diagnostic(const char *text, size_t size) {
  if (!idle || complete || used || overflow || pingId || slow ||
      channel.replySize.load() || channel.commandReady.load() || FrameRx::hasLine(usb)) return;
  memcpy(frame, text, size);
  start(frame, size);
  lastProgress = millis();
}
} // namespace

void beginTelemetryLink() {
  TelemetrySerial.addMemoryForWrite(transmitBuffer, sizeof(transmitBuffer));
  TelemetrySerial.begin(TELEMETRY_BAUD, SERIAL_8N1);
}

uint32_t telemetryDelayMs(uint32_t now) {
  if (deviceRebootPending()) return 4;
  // Teensy CDC reports ready 15 ms after DTR. Hold the first reply until then.
  const auto usbWait = (observedUsb & 1u) && !usbOnline ? 1u : usbLink.delayMs(now);
  const auto x6Wait = x6Link.delayMs(now);
  return usbWait < x6Wait ? usbWait : x6Wait;
}

void telemetry() {
  FrameRx::serviceTelemetry();
  const uint32_t now = millis();
  observedUsb = FrameRx::usbGeneration();
  usbOnline = (observedUsb & 1u) && static_cast<bool>(USBSerial);
  usbLink.poll(observedUsb, usbOnline, now);
  x6Link.poll(1, true, now);
  if (deviceRebootPending()) {
    pollDeviceReboot(usbParameters.replySize.load() || x6Parameters.replySize.load() ||
                     usbFiles.replySize.load());
    return;
  }
  char diagnostic[ParameterChannel::capacity];
  size_t length;
  bool usbOnly;
  if (!deviceRebootPending() && takeDiagnosticOutput(diagnostic, sizeof(diagnostic), length, usbOnly)) {
    usbLink.diagnostic(diagnostic, length);
    if (!usbOnly) x6Link.diagnostic(diagnostic, length);
  }
}
#endif
