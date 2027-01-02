#include "telemetry/telemetry.h"
#include "telemetry/x6_wire.h"
#include "parameters/radio_tuning.h"
#include "parameters/parameter_registry.h"
#include "config/aircraft_config.h"
#include "system/flight_lock.h"
#include "config/serial_config.h"
#include "telemetry/ground_station_service.h"
#include "parameters/parameter_service.h"
#include "system/device_reboot.h"
#include "tasks/scheduler.h"
#include "tasks/shared_state.h"
#include "system/frame_rx.h"
#include "tasks/storage_queue.h"
#include "logger/logger.h"
#include "telemetry/parameter_channel.h"
#include <stdio.h>
#include <initializer_list>
#include <string.h>

#if !COFLY_BUILD_HIL
ParameterChannel usbParameters, x6Parameters, usbFiles;

namespace {
uint8_t transmitBuffer[1024];
using ListFrame = ParameterChannel::ListFrame;
// Only bulk VALUE messages have a publication period. Single requests, BEGIN,
// END and live messages do not share a byte quota with the parameter dump.
constexpr uint32_t x6ValuePeriodMs = 50;
struct TuningStream {
  RadioTuning::Status current{};
  uint16_t revision = 1;
  uint32_t requested = 0;
  bool changed = false;
  void sample() {
    const auto next = RadioTuning::readStatus();
    for (unsigned i=0; i<RadioTuning::Count; ++i) {
      const auto &a = current.slots[i], &b = next.slots[i];
      if (a.name!=b.name || a.active!=b.active || a.value!=b.value ||
          a.binding.key!=b.binding.key || a.binding.low!=b.binding.low ||
          a.binding.high!=b.binding.high || a.binding.levels!=b.binding.levels) {
        ++revision;
        changed = true;
        break;
      }
    }
    current = next;
  }
  size_t write(char *frame,size_t size) {
    X6::Writer w(frame,size,X6::Tuning,requested);
    w.put16(revision);
    for (const auto &s : current.slots) {
      w.byte(s.name ? (s.active ? 3 : 2) : s.binding.key ? 1 : 0);
      if (!s.name) continue;
      w.string(s.name);
      w.real(s.binding.low); w.real(s.binding.high); w.real(s.value);
      w.put16(s.binding.levels);
    }
    requested = 0;
    changed = false;
    return w.finish();
  }
} tuning;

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
  void serviceUsbDiagnostics(uint32_t now);
  uint32_t delayMs(uint32_t now) const;
  GroundContact contact(uint32_t now) const {
    return {contactSeen ? now - contactMs : UINT32_MAX, fileContact, stalled};
  }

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
  uint32_t contactMs = 0;
  bool contactSeen = false, fileContact = false;
  void noteContact(uint32_t now, bool file = false) {
    SharedStateGuard guard;
    contactMs = now;
    fileContact = file;
    contactSeen = true;
  }

  // Hold one whole frame through partial writes. Parameter replies remain
  // in their owner's storage and are released only at a frame boundary.
  char frame[1536]{};
  static_assert(sizeof(frame) >= UsbDiagnosticCapacity, "USB diagnostics must fit in one frame");
  const char *tx = nullptr;
  size_t length = 0, offset = 0;
  ParameterChannel *borrowed = nullptr;
  Schedule heartbeat, data, config, quality;
  bool logErrorSent = false;
  uint32_t lastLogError = 0;
  uint32_t sequence = 0, skipped = 0, stalls = 0, lastProgress = 0, slowUntil = 0;
  bool congested = false, stalled = false;
  bool readingList = false, lowBandwidth = false;
  bool revisionHeartbeat = false; // X6 capability negotiated on the existing PING.
  uint32_t nextValue = 0;

  void receive(uint32_t now);
  bool ping(uint32_t now);
  void selectFrame(uint32_t now);
  void selectRadio(uint32_t now, size_t reply);
  void send(uint32_t now);
  void throttle(uint32_t now) {
    congested = true;
    slowUntil = now + 5000;
  }
  void updateBandwidth(uint32_t now) {
    const bool low = !usb && (readingList || congested);
    if (low == lowBandwidth) return;
    lowBandwidth = low;
    // Stagger the two 10 Hz streams and LINK on both transitions.
    quality.next = now;
    data.next = now + 20;
    config.next = now + (low ? 220 : 70);
  }
  uint32_t replyWait(uint32_t now) const {
    if (!usb && readingList && channel.listFrame == ListFrame::Value &&
        int32_t(nextValue - now) > 0) return nextValue - now;
    return 0;
  }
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
    noteContact(now);
    if (*p == '1') throttle(now);
  }
  return true;
}

void Link::receive(uint32_t now) {
  if (!complete) {
    complete = FrameRx::takeLine(usb, input, used, overflow, inputEpoch);
    if (!usb && complete) {
      inputEpoch = epoch;
      if (overflow || !X6::decode(input,used)) {
        used = 0;
        overflow = complete = false;
        return;
      }
      input[used] = 0;
    }
  }
  if (!complete) return;
  const auto *p = reinterpret_cast<const uint8_t *>(input);
  if (!usb && p[1]==X6::Ping) {
    if (used==9 && p[8]<=3) {
      pingId = X6::u32(p+4);
      if (pingId) noteContact(now);
      if (pingId) revisionHeartbeat = (p[8] & 2) != 0;
      if (p[8] & 1) throttle(now);
    }
  } else if (!usb && p[1]==X6::Tuning && used==8) {
    tuning.requested = X6::u32(p+4);
  } else if (!usb || !ping(now)) {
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

void Link::selectRadio(uint32_t now, size_t reply) {
  const uint16_t period = lowBandwidth ? 400 : 100;
  const uint16_t statusPeriod = lowBandwidth ? 800 : 200;
  size_t n = 0;
  bool stream = true;
  if (heartbeat.due(now,1000,skipped)) {
    X6::Writer w(frame,sizeof(frame),X6::Heartbeat,sequence);
    w.put32(now);
    w.byte(aircraftConfigurationValid() ? aircraftId() : 0);
    w.byte(isFlightLocked());
    w.put16(tuning.revision);
    if (revisionHeartbeat) {
      w.put32(FlightParameter::revision.load(std::memory_order_relaxed));
      w.put32(groundCalibrationRevision());
    }
    n = w.finish();
  } else if (reply && channel.listFrame!=ListFrame::None && !replyWait(now)) {
    if (channel.listFrame==ListFrame::Begin) {
      readingList = true;
      updateBandwidth(now);
      nextValue = now;
    } else if (channel.listFrame==ListFrame::Value) {
      nextValue = now+x6ValuePeriodMs;
    }
    start(channel.reply,reply,&channel);
    return;
  } else if (pingId) {
    X6::Writer w(frame,sizeof(frame),X6::Ping,pingId);
    w.put32(now);
    n = w.finish();
    pingId = 0;
    stream = false;
  } else if (data.due(now,period,skipped)) {
    tuning.sample();
    n = x6GroundSample(false,false,sequence,frame,sizeof(frame));
  } else if (quality.due(now,statusPeriod,skipped)) {
    X6::Writer w(frame,sizeof(frame),X6::LinkStats,sequence);
    w.put32(now); w.byte(lowBandwidth);
    w.put16(period); w.put16(period); w.put16(statusPeriod);
    w.put32(stalls); w.put32(skipped);
    n = w.finish();
  } else if (config.due(now,period,skipped)) {
    n = x6GroundSample(true,false,sequence,frame,sizeof(frame));
  } else if (tuning.requested || tuning.changed) {
    n = tuning.write(frame,sizeof(frame));
    stream = false;
  } else {
    if (reply && !replyWait(now)) start(channel.reply,reply,&channel);
    return;
  }
  if (!n) { ++skipped; return; }
  if (stream) ++sequence;
  start(frame,n);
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

  // Repeat terminal errors for late connections and lossy radio links.
  // These are notifications, independent of periodic stream sequence numbers.
  const uint16_t failed = failedLogNumber();
  if (failed && (!logErrorSent || now - lastLogError >= 5000)) {
    const uint8_t node = aircraftConfigurationValid() ? aircraftId() : 0;
    if (usb) {
      snprintf(frame, sizeof(frame), "@COFLY\t0\tLOG_ERROR\t%u\t%u\n",
               unsigned(node), unsigned(failed));
      start(frame, strlen(frame));
    } else {
      X6::Writer w(frame, sizeof(frame), X6::LogError, 0);
      w.byte(node);
      w.put16(failed);
      start(frame, w.finish());
    }
    logErrorSent = true;
    lastLogError = now;
    return;
  }
  if (!usb) return selectRadio(now,reply);
  const uint32_t configPeriod = congested ? 1000 : 500;
  if (heartbeat.due(now, 1000, skipped)) {
    snprintf(frame, sizeof(frame), "@COFLY\t0\tHEARTBEAT\tms=%lu\tparam_rev=%lu\tcal_rev=%lu\n",
             (unsigned long)now, (unsigned long)FlightParameter::revision.load(std::memory_order_relaxed),
             (unsigned long)groundCalibrationRevision());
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
             "@COFLY\t0\tLINK\tms=%lu\tconfig_hz=%s\tstalls=%lu\tskipped=%lu\n",
             (unsigned long)now, configPeriod == 1000 ? "1" : "2",
             (unsigned long)stalls, (unsigned long)skipped);
  } else if (config.due(now, configPeriod, skipped)) {
    formatGroundConfiguration(0, frame, sizeof(frame));
  } else {
    if (reply && !replyWait(now)) {
      // The station suspends PING while browsing SD. Only count accepted SD replies.
      if (&source == &usbFiles && reply > 8) {
        const char *type = strchr(source.reply + 7, '\t'); // @COFLY<TAB>id<TAB>type
        if (type && !strncmp(type, "\tSD_", 4)) noteContact(now, true);
      }
      start(source.reply, reply, &source);
    }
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
  // Keep long parameter lists from filling the UART ring ahead of live frames.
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
        if (borrowed) {
          if (!usb && borrowed->listFrame == ListFrame::End) {
            readingList = false;
            updateBandwidth(now);
          }
          releaseReply(*borrowed);
          borrowed = nullptr;
        }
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
  if (session != epoch) {
    // Retain a complete line waiting for its mailbox. Only TX belongs to the old port.
    tx = nullptr;
    borrowed = nullptr;
    congested = stalled = readingList = lowBandwidth = false;
    pingId = sequence = skipped = stalls = 0;
    contactSeen = false;
    logErrorSent = false;
    epoch = session;
    channel.epoch.store(epoch);
    notifyParameterTask();
    if (usb) {
      discardDiagnosticOutput();
      usbFiles.epoch.store(epoch);
      wakeStorage();
    }
    if (epoch & 1u) {
      txCapacity = port.availableForWrite();
      heartbeat.next = now;
      data.next = now + 20;
      config.next = now + (usb ? 130 : 70);
      quality.next = now + (usb ? 360 : 100);
    }
  }
  if (!(epoch & 1u)) {
    if (channel.replySize.load()) releaseReply(channel);
    if (usb && usbFiles.replySize.load()) releaseReply(usbFiles);
    if (!deviceRebootPending()) receive(now);
    return;
  }
  if (congested && int32_t(now - slowUntil) >= 0) congested = false;
  if (!deviceRebootPending()) receive(now);
  updateBandwidth(now);
  if (!ready) return; // CDC may need 15 ms after DTR before the first reply.
  if (!tx) {
    lastProgress = now;
    selectFrame(now);
  }
  send(now);
}

uint32_t Link::delayMs(uint32_t now) const {
  if (!complete && FrameRx::hasLine(usb)) return 0;
  if (!(epoch & 1u)) return UINT32_MAX;
  // A queued frame can span several writes. Only an active TX needs short retries.
  if (tx) return usb ? 1u : 4u;
  if (pingId || (usb && usbFiles.replySize.load()) || (!usb && (tuning.changed || tuning.requested))) return 0;
  uint32_t wait = channel.replySize.load() ? replyWait(now) : UINT32_MAX;
  if (congested) {
    if (int32_t(slowUntil - now) <= 0) return 0;
    if (slowUntil - now < wait) wait = slowUntil - now;
  }
  for (const auto *s : {&heartbeat, &data, &config, &quality}) {
    if (int32_t(now - s->next) >= 0) return 0;
    if (s->next - now < wait) wait = s->next - now;
  }
  return wait;
}

void Link::serviceUsbDiagnostics(uint32_t now) {
  // Never replay stale diagnostics across sessions, congestion or command traffic.
  if (!usbOnline || congested || complete || used || overflow || pingId || borrowed ||
      channel.replySize.load() || channel.commandReady.load() || FrameRx::hasLine(usb) ||
      usbFiles.replySize.load() || usbFiles.commandReady.load()) {
    discardDiagnosticOutput();
    return;
  }
  // A periodic USB frame can span several writes. Keep the diagnostic queued
  // until the frame is complete and no protocol message is due.
  if (tx || delayMs(now) == 0) return;
  size_t size;
  if (takeDiagnosticOutput(frame, sizeof(frame), size)) {
    start(frame, size);
    lastProgress = now;
  }
}
} // namespace

GroundContact lastGroundContact() {
  SharedStateGuard guard;
  const uint32_t now = millis();
  const auto usb = usbLink.contact(now), radio = x6Link.contact(now);
  if (usb.online() && radio.online() && usb.stalled != radio.stalled) return usb.stalled ? radio : usb;
  return usb.ageMs <= radio.ageMs ? usb : radio;
}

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
  usbLink.serviceUsbDiagnostics(now);
}
#endif
