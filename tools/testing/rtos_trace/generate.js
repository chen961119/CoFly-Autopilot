// Package the existing viewer and a single board capture. No server or npm dependencies.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const {createHash} = require('node:crypto');
const T = require('./trace.js');

// A named test manoeuvre needs external evidence. Bind the annotations to the
// exact recording, then resolve each exported first_in_us to a real switch.
function annotations(file, bytes, trace) {
  if (!file) return {};
  const spec = JSON.parse(fs.readFileSync(file, 'utf8').replace(/^\uFEFF/, ''));
  if (spec.sha256 !== createHash('sha256').update(bytes).digest('hex'))
    throw Error('书签与追踪文件的 SHA-256 不匹配。');
  if (!Array.isArray(spec.marks) || !spec.marks.length)
    throw Error('书签文件需要非空的 marks 数组。');
  const marks = spec.marks.map(({label, task_id, first_in_us, span_us}) => {
    const lane = trace.tasks.get(task_id);
    // The viewer exports three decimal places in microseconds.
    const index = lane?.at(first_in_us + .00051);
    if (!lane || !Number.isFinite(first_in_us) || lane.k[index] !== T.IN ||
        Math.abs(lane.t[index]-first_in_us) > .00051 || typeof label !== 'string' ||
        !label.trim() || !Number.isFinite(span_us) || span_us <= 0)
      throw Error('无效书签或未找到对应的任务切入事件 ' + label);
    return {label, task_id, index, span_us};
  });
  const focus = spec.focus ?? 0;
  if (!Number.isInteger(focus) || !marks[focus]) throw Error('书签初始位置超出范围。');
  return {marks, focus, title: typeof spec.title === 'string' ? spec.title : ''};
}

function writeTimeline(input, output, bytes, trace, bookmarks) {
  if (!/\.html?$/i.test(output)) throw Error('输出文件名需要以 .html 或 .htm 结尾。');
  const payload = {name: path.basename(input), ...annotations(bookmarks, bytes, trace),
                   base64: bytes.toString('base64')};
  // Embed user data as inert JSON. Neither labels nor file names are executable.
  const read = name => fs.readFileSync(path.join(__dirname, name), 'utf8');
  const template = read('index.html');
  const marker = '<!-- embedded-recording -->';
  if (!template.includes(marker)) throw Error('查看器模板缺少记录位置。');
  const html = template.replace(marker, () =>
    '<script id="capture" type="application/json">' + JSON.stringify(payload).replace(/</g, '\\u003c') + '</script>')
    .replace(/<script src="(trace|viewer)\.js"><\/script>/g, (_, name) =>
      '<script>' + read(name + '.js').replace(/<\/script/gi, '<\\/script') + '</script>');
  fs.writeFileSync(output, html, {flag:'wx'});
}

if (require.main === module) {
  const args = process.argv.slice(2);
  const usage = 'node tools/testing/rtos_trace/generate.js traceNNN.bin [output.html] [--bookmarks marks.json]';
  if (args.includes('--help')) { console.log(usage); process.exit(0); }
  try {
    const pos = args.indexOf('--bookmarks');
    let bookmarks;
    if (pos >= 0) {
      if (!args[pos+1]) throw Error(usage);
      bookmarks = args.splice(pos, 2)[1];
    }
    const [input, output] = args;
    if (!input || args.length > 2 || !/\.bin$/i.test(input)) throw Error(usage);
    const dest = output || input.replace(/\.bin$/i, '.html');
    const bytes = fs.readFileSync(input);
    const decoder = new T.Decoder();
    decoder.add(bytes);
    const trace = decoder.finish();
    writeTimeline(input, dest, bytes, trace, bookmarks);
    console.log(path.resolve(dest));
    console.log(trace.lanes.length, '个线程，', trace.records, '个事件，丢失', trace.drops,
                trace.partial ? '，缺少完整结束标记' : '，结束标记完整');
  } catch (error) {
    console.error(error.code === 'EEXIST' ? '输出文件已存在，请另选文件名。' : error.message);
    process.exitCode = 1;
  }
}
module.exports = {writeTimeline};
