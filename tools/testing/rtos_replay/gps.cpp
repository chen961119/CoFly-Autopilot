// Inject independently encoded receiver frames via the real DMA ring, parser and GPS task.
#include <Arduino.h>
#include <FreeRTOS.h>
#include <cstdio>
#include "system/uart_rx.h"
#include "tasks/flight_tasks.h"
#include "gps/gps_filter.h"
#include "gps/ubx.h"

#if USE_GPS_M8N
using Bytes = std::vector<uint8_t>;
using FrameRx::Source;
static unsigned wakes = 0;
void FrameRx::notifyFromISR(Source source) { assert(source == Source::Gps); ++wakes; }
void FrameRx::notifyAfterControl(Source source) { assert(!criticalDepth); notifyFromISR(source); }

static Bytes ubx(uint8_t cls, uint8_t id, const Bytes &body) {
  Bytes b{0xb5, 0x62, cls, id, uint8_t(body.size()), 0};
  b.insert(b.end(), body.begin(), body.end());
  unsigned a = 0, c = 0;
  for (size_t i = 2; i < b.size(); ++i) { a += b[i]; c += a; }
  b.push_back(uint8_t(a));
  b.push_back(uint8_t(c));
  return b;
}
static void word(Bytes &b, unsigned offset, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) b[offset+i] = uint8_t(v >> (8*i));
}
static Bytes pvt(unsigned tow, int down = -1000, unsigned fix = 3, unsigned len = 92) {
  Bytes raw(len);
  word(raw, 0, tow);
  word(raw, 4, 2026 | 12 << 16 | 29 << 24);
  word(raw, 8, 13 | 52 << 8 | 3 << 16 | 7 << 24);
  word(raw, 16, -43000);
  raw[20] = fix; raw[21] = 1; raw[23] = 12;
  word(raw, 24, -1081234567);
  word(raw, 28, 345678912);
  word(raw, 32, 550000);
  word(raw, 36, 500000);
  word(raw, 40, 1200);
  word(raw, 44, 2000);
  word(raw, 48, 3000);
  word(raw, 52, -4000);
  word(raw, 56, down);
  word(raw, 60, 5000);
  word(raw, 64, 9000000);
  word(raw, 68, 120);
  word(raw, 72, 220000);
  raw[76] = 145;
  return ubx(1, 7, raw);
}
static void inject(const Bytes &b, bool damaged = false) {
  UartRx::inject(Source::Gps, b.data(), b.size(), true, damaged);
}
static unsigned service(unsigned ms) {
  nowUs += ms * 1000;
  const unsigned wait = FlightTasks::gps();
  assert(!criticalDepth && wait);
  return wait;
}
static void expectTx(const Bytes &expected) {
  assert(Serial7.tx == expected);
  Serial7.tx.clear();
}
static bool near(float a, float b) { return std::abs(a - b) < 0.0002f; }
static Gps::Diagnostics diagnostics() {
  Gps::Diagnostics result;
  Gps::read(&result);
  return result;
}

int main() {
  // Even a truncated frame containing the start of the next frame must resynchronize.
  auto good = pvt(345600000);
  for (unsigned cut = 1; cut < good.size(); ++cut) {
    Gps::Ubx::Parser parser;
    for (unsigned i = 0; i < cut; ++i) parser.push(good[i]);
    Gps::Ubx::Message message{};
    for (const auto byte : good) message = parser.push(byte);
    assert(message == Gps::Ubx::Message::PVT && parser.fix().towMs == 345600000);
  }
  Gps::Ubx::Parser parser;
  Bytes stationary(good.begin()+6, good.end()-2);
  word(stationary, 60, 80);
  stationary[11] = 3; // UTC not fully resolved
  for (auto byte : ubx(1,7,stationary)) parser.push(byte);
  assert(!parser.fix().courseValid && !parser.fix().utcValid);
  FrameRx::enableNotifications();
  Serial7.freeBytes = 0;
  assert(service(0) == 10 && Serial7.tx.empty());
  Serial7.freeBytes = 128;
  const auto search = service(10);
  expectTx({0xb5, 0x62, 0x06, 0x00, 0, 0, 0x06, 0x18});
  assert(!Gps::read().online && diagnostics().baud == 9600);
  // A preconfigured module can be at any supported rate. A full pass must
  // return to the M8N factory baud before this simulated receiver responds.
  for (unsigned baud : {38400u, 115200u, 57600u, 19200u, 230400u, 460800u, 921600u, 9600u}) {
    service(search);
    expectTx(ubx(6, 0, {}));
    assert(diagnostics().baud == baud && !diagnostics().configured);
  }
  const char nmea[] = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
  Bytes sentence(nmea, nmea + sizeof(nmea) - 1);
  auto bad = sentence;
  bad[12] ^= 1;
  inject(bad);
  service(1);
  assert(Serial7.tx.empty());
  {
    FrameRx::ControlWindow control;
    unsigned before = wakes;
    inject(sentence);
    assert(wakes == before);
  }
  Bytes port(20);
  port[0] = 1;
  word(port, 4, 0x08d0); word(port, 8, 9600);
  port[12] = 3; port[14] = 1;
  const auto retry = service(1);
  expectTx(ubx(6, 0, port));
  inject(ubx(5, 1, {6, 8})); // ACK for another command
  service(1);
  assert(Serial7.tx.empty());
  service(retry);
  expectTx(ubx(6, 0, port));
  inject(ubx(5, 1, {6, 0}));
  service(5);
  expectTx(ubx(6, 8, {200, 0, 1, 0, 1, 0}));
  inject(ubx(5, 1, {6, 8}));
  service(5);
  Bytes nav(36);
  nav[0] = 5; nav[2] = 7; nav[3] = 2;
  expectTx(ubx(6, 0x24, nav));
  inject(ubx(5, 1, {6, 0x24}));
  service(5);
  expectTx(ubx(6, 1, {1, 7, 1}));
  inject(ubx(5, 1, {6, 1}));
  service(5);
  assert(diagnostics().configured && !Gps::read().online);

  auto a = pvt(604799800);
  inject({0x55,0xb5,0xb5,0x62,1,7,255,255});
  inject(Bytes(a.begin(), a.begin()+42));
  service(0);
  assert(!Gps::read().online);
  inject(Bytes(a.begin()+42, a.end()));
  service(0);
  auto s = Gps::read();
  assert(s.online && s.valid && s.raw.utcValid && s.raw.courseValid);
  assert(s.raw.utcDate == 20261229 && s.raw.utcHms == 135203 && s.raw.nano == -43000);
  assert(s.raw.lonE7 == -1081234567 && s.raw.latE7 == 345678912);
  assert(near(s.raw.hMsl,500) && near(s.raw.course,1.5707963f) && near(s.raw.pdop,1.45f));
  assert(near(s.hMsl,500) && near(s.velocity[2],-1) && near(s.groundSpeed,5));
  assert(near(s.raw.hAcc,1.2f) && near(s.raw.vAcc,2) && near(s.raw.sAcc,0.12f));
  assert(near(s.velocity[0],3) && near(s.velocity[1],-4));

  // Repeated and out-of-order frames do not integrate again. Week boundary is valid.
  inject(a);
  inject(pvt(604799600));
  service(1);
  assert(diagnostics().outOfOrder == 2 && Gps::read().receivedMs == s.receivedMs);
  auto b = pvt(0, -3000);
  inject(b, true);
  service(1);
  assert(diagnostics().frames == 1 && diagnostics().uartErrors);
  auto broken = b;
  broken[26] ^= 4;
  inject(broken);
  service(1);
  assert(diagnostics().checksumErrors == 1 && diagnostics().frames == 1);
  inject(Bytes(b.begin(), b.end()-3)); // truncation, immediately followed by good sync
  inject(b);
  service(1);
  s = Gps::read();
  assert(s.raw.towMs == 0 && near(s.velocity[2],-2) && near(s.hMsl,500.33333f));
  inject(pvt(200, 8000, 2));
  service(1);
  assert(!Gps::read().valid && Gps::read().online && Gps::read().lastValidMs == s.lastValidMs);
  assert(near(Gps::read().velocity[2],-2));
  inject(pvt(400, 2200, 3, 84));
  service(1);
  assert(Gps::read().valid && near(Gps::read().velocity[2],2.2f));
  Bytes burst;
  for (unsigned i = 0; i < 8; ++i) {
    auto next = pvt(600 + i * 200);
    burst.insert(burst.end(), next.begin(), next.end());
  }
  inject(burst);
  service(0);
  assert(diagnostics().frames == 12 && Gps::read().raw.towMs == 2000);
  service(Gps::timeoutMs);
  assert(!Gps::read().online && !Gps::read().valid);
  inject(pvt(2000)); // stale retransmission after timeout must not restore validity
  service(0);
  assert(!Gps::read().online);
  inject(pvt(0, -7000)); // receiver reboot and iTOW reset
  service(1);
  assert(Gps::read().valid && near(Gps::read().velocity[2],-7));
  inject(ubx(5, 0, {6, 0}));
  service(1);
  assert(diagnostics().configErrors == 1);

  Gps::Filter filter;
  auto fix = s.raw;
  assert(filter.update(fix, UINT32_MAX - 100));
  filter.expire(200);
  assert(filter.sample().valid);
  for (int i=0; i<7; ++i) {
    auto poor = fix;
    poor.towMs = 200 * (i+1);
    if (i==0) poor.fixOk = false;
    if (i==1) poor.satellites = 5;
    if (i==2) poor.pdop = 2.5f;
    if (i==3) poor.hAcc = 3;
    if (i==4) poor.vAcc = 5;
    if (i==5) poor.sAcc = 0.5f;
    if (i==6) poor.latE7 = 900000001;
    assert(filter.update(poor, 300+i) && !filter.sample().valid);
  }
  // A complete packet is recoverable after ring overwrite; no partial borrowed prefix.
  inject(Bytes(4096, 0x01));
  inject(pvt(200, 1100));
  service(0);
  assert(Gps::read().raw.towMs == 200 && diagnostics().uartErrors > 1);
  puts("OK GPS: DMA, baud/ACK, UBX, resync, week wrap, quality, filtering, expiry, recovery");
}
#else
void FrameRx::notifyFromISR(FrameRx::Source) {}
void FrameRx::notifyAfterControl(FrameRx::Source) {}
int main() {}
#endif
