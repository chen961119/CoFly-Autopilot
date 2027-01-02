'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs');
const T=require('./trace.js');
const bytes=fs.readFileSync(process.argv[2]);
// Replace the first CREATE name while retaining the activation and following records.
for(const [key,expected] of [['IMU','IMUSensor'],['IMUSensor','IMUSensor'],
                            ['AirSensor','AirspeedSensor'],['AirspeedSensor','AirspeedSensor'],
                            ['Control','ImuBasedControl'],['ImuBasedControl','ImuBasedControl'],
                            ['Airspeed','AirspeedBasedControl'],['AirspeedBasedCon','AirspeedBasedControl']]){
  const copy=Buffer.from(bytes);
  copy.fill(0,520,536);
  copy.write(key,520,16,'ascii');
  const decoder=new T.Decoder();
  decoder.add(copy);
  const trace=decoder.finish();
  assert.equal(trace.tasks.get(1).name,expected);
  assert(Array.from(T.csv(trace)).some(row=>row.startsWith('1,'+expected+',')));
}
for(const block of [1,7,9,11,512,521,bytes.length]) {
  const d=new T.Decoder();
  for(let i=0;i<bytes.length;i+=block) d.add(bytes.subarray(i,i+block));
  d.finish();
  assert.deepEqual(d.lanes.map(l=>l.name),['IMUSensor','Radio']);
  assert.equal(T.landmarks(d).marks[0].label,'首次 IMUSensor');
  assert.equal(d.time,140);
  assert.equal(d.drops,2);
  assert.deepEqual(d.gaps,[[96,120,2]]);
  assert.equal(d.partial,false);
  const [imu,radio]=d.lanes;
  assert.equal(radio.deleted,true);
  assert.deepEqual([radio.createdAt,radio.deletedAt],[0,130]);
  assert.equal(d.current(5),radio);
  assert.equal(d.current(22),imu);
  assert.equal(d.current(51),radio);
  assert.equal(d.current(105),null);
  assert.equal(imu.total,28);
  const a=Array.from(radio.activations());
  assert.equal(a.length,4);
  assert.deepEqual([a[0].ready,a[0].start,a[0].stop,a[0].cpu,a[0].slices,a[0].wait],[1,4,54,14,2,3]);
  assert.deepEqual(radio.activation(radio.at(51)),a[0]);
  assert.equal(a[1].cpu,6);
  assert.equal(a[2].complete,false);
  assert.equal(a[3].complete,false);
  assert.equal(a[3].ready,null);
  assert.equal(radio.total,30);
  assert.match(Array.from(T.csv(d)).join(''),/Radio,4,1.000,4.000,54.000,3.000,14.000,53.000,2,1,block/);
}
const tail=new T.Decoder();
tail.add(bytes.subarray(0,bytes.length-3));
assert.equal(tail.finish().partial,true);
assert.throws(()=>new T.Decoder().add(new Uint8Array(512)));
console.log('OK CFT1 clock wrap, wrapped create, split file reads, loss boundaries, preemption, deletion, CSV and truncated files');
