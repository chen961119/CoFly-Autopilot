// Production parameter sync, three independent registries, in-memory SD and CAN.
#include "parameters/parameter_sync.h"
#include "storage/parameter_sd.h"
#include "tasks/storage_queue.h"
#include <SD.h>
#include <cassert>
#include <cstdio>
#include <vector>
using namespace ParameterSync;
bool runStorageOperation(StorageOperation op, void *context) { return op(context); }

struct Board {
  int32_t mode = 0;
  float gain = 1, trim = 1500;
  FlightParameter fields[3] = {
    {"flight_mode",&mode,0,1,"Control","Mode"},
    {"Kp_pitch_angle",&gain,0,10,"Attitude","P"},
    {"pwm_channel1_trim",&trim,1000,2000,"Actuator","Local calibration"}
  };
  LocalList list;
  size_t gainIndex() const { return findParameterIndex(fields,3,"Kp_pitch_angle"); }
  // Model the local change event. telemetry.cpp drives real SET, RESET_SD and RC writes.
  void editGain(float value) {
    if (gain == value) return;
    gain = value;
    list.queue(fields[gainIndex()]);
  }
  void boot() {
    list.begin(fields,3);
    list.restore();
    assert(list.selected(findParameterIndex(fields,3,"flight_mode")) && !list.selected(gainIndex()));
    assert(list.eligible(2) && !list.selected(2));
  }
};
static Board nodes[3];
static Board *target;
static bool deliver(Board &board, const Packet &packet) {
  target = &board;
  return board.list.receive(packet, [](size_t i,double value) {
    target->fields[i].write(value);
    return true;
  });
}
static void idle() {
  Packet packet;
  for (int step=0;step<1000;++step)
    for (auto &b : nodes) assert(!b.list.next(packet));
}
static Packet broadcast(unsigned source, unsigned online=7) {
  Packet packet;
  assert(nodes[source].list.next(packet));
  for (unsigned j=0;j<3;++j)
    if (j!=source && (online & (1<<j))) assert(deliver(nodes[j],packet));
  return packet;
}

static void independentLists() {
  static_assert(sizeof(Packet)==8);
  for (unsigned source=0;source<3;++source) {
    for (unsigned i=0;i<3;++i) {
      nodes[i].gain = 3.f + 2.f*i;
      nodes[i].mode = i%2;
      nodes[i].boot();
    }
    idle(); // Distinct saved modes and gains must not fight at power-up.
    auto &origin = nodes[source];
    const size_t idx = origin.gainIndex();
    const float value = origin.gain;
    assert(origin.list.select(idx,true));
    auto first = broadcast(source);
    idle();
    for (unsigned i=0;i<3;++i) {
      assert(nodes[i].gain == value);
      assert(nodes[i].list.selected(nodes[i].gainIndex()) == (i==source));
    }
    auto &other = nodes[(source+1)%3];
    other.editGain(2);
    idle();
    origin.editGain(4.25f);
    broadcast(source);
    assert(other.gain == 4.25f && !other.list.selected(other.gainIndex()));
    assert(origin.list.select(idx,false));
    idle();
    origin.editGain(6);
    idle();
    assert(other.gain == 4.25f);
    assert(origin.list.select(idx,true)); // edit first, check second
    broadcast(source);
    assert(other.gain == 6);
    for (uint32_t bad : {0x7fc00000u,0x7f800000u,0xc0800000u,0x42480000u})
      assert(!deliver(other,{first.key,bad}) && other.gain==6);
    assert(!deliver(other,{0,0}) && !deliver(other,{0xfffffff0,0}));
    origin.mode = 1-origin.mode;
    origin.list.queue(origin.fields[findParameterIndex(origin.fields,3,"flight_mode")]);
    auto mode = broadcast(source);
    for (auto &b : nodes) assert(b.mode==origin.mode);
    assert(!deliver(other,{mode.key,2}));
    idle();
  }
  puts("OK A/B/C as source: check, edit, uncheck, edit then check, reordered registry, validation, mode");
}

static void sharedKeys() {
  auto &a=nodes[0], &b=nodes[1], &c=nodes[2];
  for (auto &node : nodes) node.boot();
  for (unsigned i=0;i<3;++i) {
    auto &node=nodes[i];
    assert(node.list.select(node.gainIndex(),true));
    broadcast(i);
    idle();
    node.editGain(1.5f + i);
    const auto packet = broadcast(i);
    for (auto &peer : nodes) {
      assert(peer.gain==node.gain);
      assert(deliver(peer,packet)); // duplicate writes still cannot echo
    }
    idle();
  }
  a.editGain(5.5f);
  broadcast(0,3); // C unplugged
  idle();
  assert(c.gain!=a.gain && b.gain==a.gain);
  assert(a.list.select(a.gainIndex(),false) && b.list.selected(b.gainIndex()));
  idle();
  assert(a.list.select(a.gainIndex(),true));
  broadcast(0);
  assert(c.gain==5.5f);
  // Simultaneous writers may see different last arrivals. Neither may echo.
  a.editGain(6); b.editGain(7);
  Packet fromA,fromB;
  assert(a.list.next(fromA) && b.list.next(fromB));
  assert(deliver(b,fromA) && deliver(a,fromB));
  assert(deliver(c,fromA) && deliver(c,fromB));
  assert(a.gain==7 && b.gain==6 && c.gain==7);
  idle();
  assert(b.list.select(b.gainIndex(),false) && b.list.select(b.gainIndex(),true));
  broadcast(1);
  assert(a.gain==6 && b.gain==6 && c.gain==6);
  idle();
  puts("OK 2/3 checked: zero echoes over 1000 polls, no offline replay, crossing writes and explicit resend");
}

static void capacityAndQueue() {
  static_assert(capacity==32);
  constexpr unsigned n=190;
  float values[n]{};
  char names[n][24];
  std::vector<FlightParameter> fields;
  for (unsigned i=0;i<n;++i) {
    snprintf(names[i],sizeof(names[i]),"gain_%u",i);
    fields.emplace_back(names[i],&values[i],0,10,"Control","Test");
  }
  LocalList list;
  list.begin(fields.data(),n);
  for (unsigned i=100;i<132;++i) assert(list.select(i,true));
  assert(list.full() && !list.select(189,true));
  // Even a full checklist accepts an incoming update for an unselected parameter.
  static float *destination;
  destination=values;
  assert(list.receive({fields[189].syncKey,0x40000000},[](size_t i,double value) {
    destination[i]=static_cast<float>(value); return true;
  }));
  assert(values[189]==2 && !list.selected(189));
  assert(list.select(104,false) && list.select(189,true) && list.full());
  Mailboxes queue;
  Packet packet;
  for (unsigned i=0;i<capacity;++i) assert(list.next(packet) && queue.accept(packet));
  assert(!list.next(packet) && !queue.accept(packet));
  for (unsigned i=0;i<capacity;++i) {
    assert(queue.take(packet));
    const unsigned index = i==4 ? 189 : i+100;
    assert(packet.key==fields[index].syncKey);
  }
  assert(!queue.take(packet));
  values[131]=3.25f;
  assert(!list.next(packet)); // Raw memory is no longer polled.
  list.queue(fields[131]);
  assert(list.next(packet) && packet.key==fields[131].syncKey && !list.next(packet));
  // Reuse a slot while it still has an unsent write. No stale key may escape.
  list.queue(fields[131]);
  assert(list.select(131,false) && !list.next(packet));
  assert(list.select(131,true) && list.next(packet) && !list.next(packet));
  list.queue(fields[131]);
  list.queue(fields[100]);
  assert(list.receive({fields[131].syncKey,0x40800000},[](size_t i,double value) {
    destination[i]=static_cast<float>(value); return true;
  }));
  assert(values[131]==4 && list.next(packet) && packet.key==fields[100].syncKey);
  assert(!list.next(packet));
  char allowed[maskBytes], selected[maskBytes];
  uint32_t namesCrc;
  list.masks(allowed,selected,namesCrc);
  assert(selected[0]=='0' && selected[26]=='e' && selected[47]=='2');
  uint32_t keys[capacity];
  assert(list.snapshot(keys)==capacity);
  list.begin(fields.data(),n);
  list.restore(keys,capacity);
  assert(list.full() && list.selected(189) && !list.selected(104) && !list.next(packet));
  puts("OK 32 local slots, independent receiving when full, burst queue, restore, high registry index");
}

static void storagePolicy() {
  int32_t key=111, id=1;
  float radio=1520, pwm=1500;
  FlightParameter fields[] = {
    {"RC1_TRIM",&radio,800,2200,"Radio","RC trim"},
    {"pwm_channel1_trim",&pwm,1000,2000,"Actuator","PWM trim"},
    {"RC5_TUNE_KEY",&key,0,INT32_MAX,"RC tuning","Map",ParameterStorage::SD,ParameterEffect::Immediate,true},
    {"aircraft_id",&id,0,3,"Aircraft","ID",ParameterStorage::EEPROM}
  };
  LocalList list;
  list.begin(fields,4);
  Packet packet;
  for (unsigned i=0;i<3;++i) {
    assert(list.select(i,true) && list.next(packet) && packet.key==fields[i].syncKey);
    assert(!list.next(packet));
  }
  assert(!list.eligible(3) && !list.select(3,true) && !fields[3].syncKey);
  char allowed[maskBytes], checked[maskBytes];
  uint32_t crc;
  list.masks(allowed,checked,crc);
  assert(!strcmp(allowed,"7") && !strcmp(checked,"7"));
  puts("OK Radio, Actuator and RC_MAP fields selectable, EEPROM excluded");
}

static void storage() {
  auto &a=nodes[0];
  a.mode=0; a.gain=1;
  double values[]={0,1,1500};
  Packet out;
  auto boot = [&]() {
    ParameterSD::initialize(true,a.fields,3,values,[](size_t i,double v) {
      return validParameterValue(nodes[0].fields[i],v);
    });
    local.begin(a.fields,3);
    ParameterSD::loadSync();
    assert(!local.next(out));
  };
  memory.clear();
  boot();
  assert(local.selected(0) && !local.selected(1));
  assert(local.select(1,true) && local.next(out));
  assert(ParameterSD::save(values));
  assert(memory.count("psync1.bin") && memory["psync1.bin"].size()==20);
  auto original=memory["psync1.bin"];
  values[1]=4.5; a.gain=4.5f;
  assert(ParameterSD::save(values));
  assert(memory["psync1.bin"]==original && !memory.count("psync0.bin"));
  a.gain=7; // Independently loaded profile: a checklist can never restore a value.
  boot();
  assert(local.selected(0) && local.selected(1) && a.gain==7);
  assert(local.select(0,false) && local.select(1,false) && !local.next(out));
  assert(ParameterSD::save(values));
  assert(memory["psync0.bin"].size()==12); // An explicit empty list survives reboot.
  boot();
  assert(!local.selected(0) && !local.selected(1));
  assert(local.select(1,true));
  ParameterSD::saveEnabled=0;
  assert(!ParameterSD::save(values));
  ParameterSD::saveEnabled=1;
  boot();
  assert(!local.selected(1));
  memory["psync0.bin"][4]^=1;
  boot();
  assert(local.selected(0) && local.selected(1));
  assert(memory.count("params.cfg") && memory.count("params_backup.cfg"));
  puts("OK local SD keys only, silent boot, empty list, disabled writes, fallback after corruption");
}

static void renamedModelSettings() {
  float angle = 6, rate = 130;
  FlightParameter old[] = {
      {"ibs_roll_max_accel",&angle,0,1000,"IBS","Angle"},
      {"ibs_roll_max_jerk",&rate,0,100000,"IBS","Rate"}};
  FlightParameter current[] = {
      {"ibs_roll_angle_jerk",&angle,0,1000,"IBS","Angle"},
      {"ibs_roll_rate_jerk",&rate,0,100000,"IBS","Rate"}};
  LocalList list;
  Packet packet;
  for (size_t i = 0; i < 2; ++i) {
    list.begin(old,2);
    assert(list.select(i,true));
    uint32_t keys[capacity];
    assert(list.snapshot(keys)==1);
    list.begin(current,2);
    list.restore(keys,1);
    assert(list.selected(i) && !list.selected(1-i) && !list.next(packet));
    assert(list.snapshot(keys)==1 && keys[0]==current[i].syncKey);
  }
  puts("OK IBS angle/rate jerk: restored old selections without a boot broadcast");
}

int main() {
  renamedModelSettings();
  std::swap(nodes[2].fields[0],nodes[2].fields[1]);
  independentLists();
  sharedKeys();
  capacityAndQueue();
  storagePolicy();
  storage();
}
