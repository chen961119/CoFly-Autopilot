// Use exactly the browser's activation grouping, including wrap and loss handling.
'use strict';
const fs = require('node:fs');
const trace = require('../rtos_trace/trace.js');
const [input, output, html] = process.argv.slice(2);
const decoder = new trace.Decoder();
const bytes = fs.readFileSync(input);
decoder.add(bytes);
const data = decoder.finish();
if (html) require('../rtos_trace/generate.js').writeTimeline(input, html, bytes, data);
const tasks = data.lanes.map(lane => ({
  id: lane.id, name: lane.name, priority: lane.priority,
  created_us: lane.createdAt ?? null, deleted_us: lane.deletedAt ?? null,
  first_in_us: lane.t[lane.k.subarray(0, lane.n).indexOf(trace.IN)] ?? null,
  switches_in: lane.count, running_us: lane.total,
}));
const fd = fs.openSync(output, 'wx');
try {
  let block = '';
  for (const line of trace.csv(data)) {
    block += line;
    if (block.length >= 524288) { fs.writeFileSync(fd, block); block = ''; }
  }
  if (block) fs.writeFileSync(fd, block);
} finally { fs.closeSync(fd); }
process.stdout.write(JSON.stringify({
  tasks, events: data.records, hz: data.hz, duration_us: data.time, drops: data.drops,
  gaps: data.gaps, ended: data.ended, partial: data.partial, trailing_bytes: data.tail.length
}));
