'use strict';
const T=SchedulerTrace, $=id=>document.getElementById(id);
const canvas=$('canvas'), c=canvas.getContext('2d');
const topPad=32, row=26, label=234;
const roles=new Map(Object.entries({
  Startup:'CoFly 启动任务。初始化硬件、存储和控制器，创建业务任务后自删除。',
  'Tmr Svc':'FreeRTOS 软件定时器服务。Teensy 每 1 ms 用 event_t 推进 MillisTimer。系统 Tick 中断本身没有单独的线程行。',
  EVENT:'Teensy 事件服务。等待 EventResponder 通知，处理挂起的回调。没有事件时可一直阻塞。',
  YIELD:'Teensy 兼容任务。每 10 ms 计划调用 yield()，按启用标志处理串口和 EventResponder 回调。优先级低，可能推迟运行。',
  IDLE:'FreeRTOS 空闲任务。空闲时运行并回收自删除任务的资源。它通常一直就绪，频繁切入或完整激活数为零都可能正常。',
  IMUSensor:'约每 2 ms 读 FIFO、滤波、发布本机状态。有效陀螺仪批次可唤醒 ImuBasedControl。',
  ImuBasedControl:'按本轮模式执行手动或增稳控制。成功提交结果后通知 Mixer。',
  Mixer:'接收混控或锁定通知，分配并写入输出。调度切片不显示实际 PWM 边沿。',
  Links:'处理左右机状态和指令收发。可由接收、新状态或新指令唤醒。切入次数不等于单侧帧数。',
  Radio:'接收遥控数据并通知 Flight Mode Manager。在 SBUS 配置下，无新输入时通常处于阻塞状态。',
  'Flight Mode Manager':'根据遥控快照和参数生成飞行模式、目标与杆量。参数变更也可能唤醒本任务。',
  AirspeedSensor:'启动时检测到空速计才创建。校零后，约每 5 ms 采集滤波，主机约每 20 ms 发布。',
  AirspeedBasedControl:'等待空速样本，更新控速油门或回退值。无空速计时可能仅启动切入一次。',
  HMI:'处理按键、模式指示和屏幕传输。任务调度周期与整屏刷新周期不同。',
  Rotate:'检测到角度传感器时创建，负责角度采集和标定。',
  Logger:'约每 20 ms 采集一份日志快照，交给 Storage 写入。',
  Parameters:'响应参数请求、遥控调参和标定结果。没有请求时等待通知。',
  Telemetry:'处理 USB 和数传收发、主动遥测、诊断输出及发送超时。',
  Storage:'处理日志、参数持久化、SD 文件操作和可选的调度追踪。长激活中可多次切出，分段查看对控制的影响。'
}));
let data, source, span, left, cursor, width, selected, playing=false, lastTick=0, drag=null, generation=0;
const clamp=(x,min,max)=>Math.max(min,Math.min(x,max));
const us=x=>x==null?'—':x.toFixed(2)+' µs';
const stamp=t=>Math.abs(t)>=1e6?(t/1e6).toFixed(5)+' s':(t/1000).toFixed(3)+' ms';
const position=t=>span<=20000 ? us(t) : stamp(t);
const plot=()=>width-label-13;
const toX=t=>label+(t-left)*plot()/span;
const toTime=x=>left+(x-label)*span/plot();
const length=()=>Math.max(data.time,1);

const heading=document.querySelector('h1'), defaultHeading=heading.textContent;
function show(trace,name,demo=false,options={}) {
  pause(); data=trace; source=name; selected=null; left=0; cursor=demo?300:0;
  span=Math.min(length(),demo?5000:20000);
  heading.textContent=options.title || defaultHeading;
  document.title='CoFly · '+heading.textContent;
  $('source').textContent=name;
  $('status').textContent=data.lanes.length+' 个线程　'+data.records.toLocaleString()+' 个事件　'+
    stamp(data.time)+'　'+(data.hz/1e6)+' MHz　丢失 '+data.drops.toLocaleString()+
    (data.partial?'　记录不完整':'　结束标记完整');
  const warnings=[];
  if(data.partial) warnings.push('缺少完整结束标记，仅显示可验证的切片。');
  if(data.drops) warnings.push('存在 '+data.gaps.length+' 个记录缺口，缺口两侧的激活分开处理。');
  $('alert').textContent=warnings.join(' ');
  const lane=data.lanes.find(r=>r.name===(demo?'Mixer':'Startup')) || data.lanes[0];
  const index=lane.k.subarray(0,lane.n).indexOf(T.IN);
  if(index>=0) selected={lane,index};
  resize(); detail();
  $('marks').replaceChildren();
  if(!demo) setMarks(options.marks ? options : T.landmarks(trace));
}
function setMarks({marks,focus}) {
  if(!marks.length) return;
  const box=$('marks');
  box.append('跳转到');
  const buttons=marks.map(mark=>{
    const lane=data.tasks.get(mark.task_id), index=mark.index;
    const b=document.createElement('button');
    b.textContent=mark.label;
    b.title=lane.name+' · '+stamp(lane.t[index]);
    b.onclick=()=>{
      pause();
      selected={lane,index}; cursor=lane.t[index];
      span=clamp(mark.span_us,Math.min(10,length()),length());
      left=(lane.activation(index)?.ready ?? cursor)-span*.1;
      for(const other of buttons) other.setAttribute('aria-pressed',String(other===b));
      draw(); detail();
    };
    box.append(b);
    return b;
  });
  buttons[focus].click();
}
async function loadFile(file) {
  if(!file) return;
  const token=++generation;
  pause();
  try {
    const d=new T.Decoder(), chunk=2**21;
    for(let p=0;p<file.size;p+=chunk) {
      const bytes=new Uint8Array(await file.slice(p,p+chunk).arrayBuffer());
      if(token!==generation) return;
      d.add(bytes);
      $('alert').textContent='正在解析 '+file.name+'　'+Math.round((p+bytes.length)/file.size*100)+'%';
    }
    show(d.finish(),file.name);
  } catch(e) { $('alert').textContent='未切换文件。'+e.message; }
}
function resize() {
  if(!data) return;
  const dpr=window.devicePixelRatio || 1, h=topPad+data.lanes.length*row;
  canvas.style.height=h+'px';
  width=canvas.clientWidth;
  canvas.width=Math.round(width*dpr); canvas.height=Math.round(h*dpr);
  c.setTransform(dpr,0,0,dpr,0,0);
  draw();
}
function draw() {
  if(!data || plot()<=0) return;
  const h=topPad+data.lanes.length*row, current=data.current(cursor);
  $('current').textContent=current?'运行中 · '+current.name:'无切片';
  left=clamp(left,0,length()-span);
  c.clearRect(0,0,width,h);
  c.fillStyle='#f4f7fb'; c.fillRect(0,0,width,topPad);
  c.font='12px "Segoe UI","Microsoft YaHei",sans-serif';
  c.fillStyle='#546b80';c.fillText('线程',15,22);c.fillText('优先级',label-49,22);
  for(let i=0;i<data.lanes.length;i++) {
    const lane=data.lanes[i], y=topPad+row*i;
    c.fillStyle=selected?.lane===lane?'#e5f5f3':i%2?'#f8fafc':'#ffffff'; c.fillRect(0,y,width,row);
    c.fillStyle='#173146';c.font='600 13px Consolas, monospace';c.fillText(lane.name,15,y+18,label-69);
    c.fillStyle='#63778a';c.font='12px Consolas, monospace';c.fillText(lane.priority,label-34,y+17);
    c.fillStyle='#e5ebf0'; c.fillRect(label,y+row/2,plot(),1);
    if(lane===current) {c.fillStyle='#07867c'; c.fillRect(0,y+4,5,row-8);}
  }
  const target=span*105/plot(), unit=10**Math.floor(Math.log10(target));
  const step=unit*[1,2,5,10].find(n=>unit*n>=target);
  c.font='12px Consolas, monospace';
  for(let t=Math.ceil(left/step)*step;t<=left+span;t+=step) {
    const x=toX(t);
    c.fillStyle='#dce4eb';c.fillRect(x,topPad,1,h-topPad);
    c.fillStyle='#506b7d';
    const txt=step>=1e6?(t/1e6).toFixed(1)+' s':step>=1000?(t/1000).toFixed(1)+' ms':t.toFixed(step<1?1:0)+' µs';
    if(x+c.measureText(txt).width<width) c.fillText(txt,x+3,23);
  }
  c.save(); c.beginPath(); c.rect(label-5,topPad,plot()+10,h-topPad); c.clip();
  for(const [a,b] of data.gaps) {
    if(a>left+span || b<left) continue;
    c.fillStyle='#ffd5d2';c.fillRect(toX(a),topPad,Math.max(2,toX(b)-toX(a)),h-topPad);
  }
  data.lanes.forEach((lane,r)=>{
    const y=topPad+row*(r+.5), first=Math.max(0,lane.at(left)), last=lane.at(left+span);
    if(last-first>plot()*4) {
      // Multiple events per pixel. Limit work on long captures, including playback.
      for(let x=0;x<plot();x++) {
        const a=lane.at(toTime(label+x)), b=lane.at(toTime(label+x+1));
        if(a===b && !T.running(lane.k[a]) && !T.waiting(lane.k[a])) continue;
        if(!(lane.k[a+1]<T.GAP) && a===b) continue;
        c.fillStyle=b>a?'#68aca8':T.waiting(lane.k[a])?'#e9b451':'#07867c';
        c.fillRect(label+x,y-6,1,12);
      }
    } else {
      for(let i=first;i<=last;i++) {
        const k=lane.k[i], x=toX(lane.t[i]), next=lane.k[i+1];
        if(k===T.CREATE || k===T.DELETE) {
          c.fillStyle=k===T.CREATE?'#2677c1':'#c44946';c.font='bold 16px sans-serif';
          c.fillText(k===T.CREATE?'◆':'×',x-5,y+6);
        } else if(next && next<T.GAP && (T.running(k)||T.waiting(k))) {
          const x1=Math.max(x,label), x2=Math.min(toX(lane.t[i+1]),width-13);
          const height=T.running(k)?18:7;
          c.fillStyle=T.running(k)?'#07867c':'#e9b451';
          c.fillRect(x1,y-height/2,Math.max(.9,x2-x1),height);
        }
      }
    }
    if(selected?.lane===lane) {
      const a=lane.activation(selected.index);
      if(a) {
        const x=Math.max(label,toX(lane.t[a.begin])), end=Math.min(width-13,toX(lane.t[a.next-1]));
        if(end>=x) { c.strokeStyle='#173a59'; c.strokeRect(x-1,y-12,Math.max(3,end-x+2),24); }
      }
    }
  });
  const x=toX(cursor);
  if(x>=label && x<=width-12) {c.fillStyle='#d55643';c.fillRect(x,topPad,1.5,h-topPad);}
  c.restore();
  $('window').textContent='可见区间　'+position(left)+' – '+position(left+span);
  $('position').textContent=position(cursor); $('scrub').value=Math.round(1e6*cursor/length());
}
function detail() {
  const lane=selected?.lane, i=selected?.index, a=lane?.activation(i);
  $('role').textContent=roles.has(lane?.name) ? lane.name+'　'+roles.get(lane.name) : '';
  const items=[
    ['线程 / 事件',lane?lane.name+' · '+T.labels[lane.k[i]]:'请选择切片'],
    ['就绪时刻',us(a?.ready)],['首次切入',us(a?.start)],['首次等待',us(a?.wait)],
    ['累计运行',us(a?.cpu)],['运行片段',a?a.slices+' 段':'—']
  ];
  $('detail').replaceChildren(...items.map(([title,value])=>{
    const el=document.createElement('div'), label=document.createElement('span'), count=document.createElement('strong');
    label.textContent=title; count.textContent=value; el.append(label,count);return el;
  }));
  $('info').textContent=!lane?'点击一段运行或等待区间查看详情。':
    'ID '+lane.id+'　创建 '+us(lane.createdAt)+'　删除 '+us(lane.deletedAt)+'　事件时刻 '+us(lane.t[i])+'　'+(a?.complete?
      '结束 '+us(a.stop)+'　从就绪到结束 '+us(a.stop-a.ready)+'　切片间等待 '+us(Math.max(0,a.stop-a.start-a.cpu)):
      a?'记录不完整，仅统计已结束的切片。':'该事件没有对应的执行区间。')+
    '　全程切入 '+lane.count.toLocaleString()+' 次，累计运行 '+stamp(lane.total)+
    (data.time && !data.partial && !data.gaps.length ? '，占记录时长 '+(100*lane.total/data.time).toFixed(2)+'%' : '');
}
function zoom(s,focus=cursor) {
  const anchor=focus>=left && focus<=left+span?focus:left+span/2;
  const at=(anchor-left)/span;
  span=clamp(s,Math.min(10,length()),length());left=anchor-span*at;draw();
}
function seek(t) {
  cursor=clamp(t,0,length());
  if(cursor<left || cursor>left+span) left=cursor-span*.22;
  draw();
}
function step(direction) {
  pause();
  let choice=null, best=Infinity;
  for(const lane of data.lanes) {
    let i=lane.at(cursor)+(direction>0?1:0);
    while(i>=0 && i<lane.n) {
      const delta=direction*(lane.t[i]-cursor);
      if(delta>=best) break;
      if(delta>0 && lane.k[i]===T.IN) {choice={lane,index:i};best=delta;break;}
      i+=direction;
    }
  }
  if(choice) {selected=choice;seek(choice.lane.t[choice.index]);detail();}
}
function pause() {playing=false;$('play').textContent='▶ 回放';}
function update(time) {
  if(!playing) return;
  const elapsed=Math.min(100,time-lastTick);
  lastTick=time; seek(cursor+elapsed*1000*Number($('speed').value));
  if(cursor>=length()) {pause();return;}
  requestAnimationFrame(update);
}
$('play').onclick=()=>{
  if(playing) return pause();
  if(cursor>=length()) seek(0);
  playing=true; $('play').textContent='Ⅱ 暂停';lastTick=performance.now(); requestAnimationFrame(update);
};
$('scrub').oninput=e=>{pause();seek(length()*e.target.value/1e6);};
$('prev').onclick=()=>step(-1); $('next').onclick=()=>step(1);
$('zoomIn').onclick=()=>zoom(span/2);$('zoomOut').onclick=()=>zoom(span*2);$('all').onclick=()=>zoom(length());
document.querySelectorAll('[data-span]').forEach(b=>b.onclick=()=>zoom(Number(b.dataset.span)));
$('file').onchange=e=>{loadFile(e.target.files[0]);e.target.value='';};
window.addEventListener('dragover',e=>e.preventDefault());
window.addEventListener('drop',e=>{e.preventDefault();loadFile(e.dataTransfer.files[0]);});
window.addEventListener('resize',resize);
canvas.addEventListener('wheel',e=>{
  if(e.offsetX<label) return;
  e.preventDefault();zoom(span*(e.deltaY>0?1.4:.7),toTime(e.offsetX));
},{passive:false});
canvas.onpointerdown=e=>{
  pause(); drag={x:e.offsetX,left}; canvas.setPointerCapture(e.pointerId);$('tooltip').style.display='none';
};
function hit(e) {
  const lane=data.lanes[Math.floor((e.offsetY-topPad)/row)];
  if(!lane || e.offsetX<label) return null;
  const t=toTime(e.offsetX);
  let index=lane.at(t);
  if(index+1<lane.n && [T.CREATE,T.DELETE].includes(lane.k[index+1]) && toX(lane.t[index+1])-e.offsetX<5) ++index;
  if(index<0 || lane.k[index]>=T.GAP) return null;
  const k=lane.k[index];
  if((!T.running(k) && !T.waiting(k) || !(lane.k[index+1]<T.GAP)) && Math.abs(toX(lane.t[index])-e.offsetX)>6) return null;
  return {lane,index};
}
canvas.onpointerup=e=>{
  if(drag && Math.abs(e.offsetX-drag.x)<4 && e.offsetX>=label) {
    selected=hit(e); seek(toTime(e.offsetX));detail();
  } else if(drag && Math.abs(e.offsetX-drag.x)<4 && e.offsetX<label) {
    const lane=data.lanes[Math.floor((e.offsetY-topPad)/row)];
    if(lane) {selected={lane,index:0};draw();detail();}
  }
  drag=null;
};
canvas.onpointercancel=()=>drag=null;
canvas.onpointerleave=()=>$('tooltip').style.display='none';
canvas.onpointermove=e=>{
  if(drag) {left=drag.left-(e.offsetX-drag.x)*span/plot();draw();return;}
  const target=hit(e), tip=$('tooltip');
  const rowLane=data.lanes[Math.floor((e.offsetY-topPad)/row)];
  if(e.offsetX<label && rowLane) {
    tip.textContent=rowLane.name+' · 创建优先级 '+rowLane.priority+'\n'+(roles.get(rowLane.name)||'点击查看生命周期');
  } else if(target) {
    const {lane,index:i}=target, k=lane.k[i];
    tip.textContent=lane.name+'　'+T.labels[k]+'\n'+us(lane.t[i])+
      ((T.running(k)||T.waiting(k)) && lane.k[i+1]<T.GAP?'　持续 '+us(lane.t[i+1]-lane.t[i]):'');
  } else {tip.style.display='none';return;}
  tip.style.display='block';tip.style.left=Math.min(innerWidth-tip.offsetWidth-8,e.clientX+14)+'px';
  tip.style.top=Math.min(innerHeight-tip.offsetHeight-8,e.clientY+14)+'px';
};
$('export').onclick=async()=>{
  pause();
  const trace=data, name=source.replace(/\.bin$/i,'')+'-activations.csv';
  const button=$('export');button.disabled=true;
  let stream;
  try {
    if(window.showSaveFilePicker) stream=await (await showSaveFilePicker({suggestedName:name})).createWritable();
    const parts=[];let block='';
    for(const line of T.csv(trace)) {
      block+=line;
      if(block.length>=524288) {
        if(stream) await stream.write(block); else parts.push(block);
        block='';await new Promise(resolve=>setTimeout(resolve,0));
      }
    }
    if(stream) {await stream.write(block);await stream.close();}
    else {
      parts.push(block);const a=document.createElement('a');
      a.href=URL.createObjectURL(new Blob(parts,{type:'text/csv'}));a.download=name;a.click();
      setTimeout(()=>URL.revokeObjectURL(a.href),5000);
    }
  } catch(e) {if(e.name!=='AbortError') $('alert').textContent='导出失败。'+e.message;}
  finally {button.disabled=false;}
};

// A synthetic, single-core schedule. It is never labeled as a board capture.
function demo() {
  ++generation;
  const d=new T.Decoder(), t=new Uint8Array(4096), v=new DataView(t.buffer);
  v.setUint32(0,0x31544643,true); v.setUint32(4,600000000,true);
  let p=512;
  const names=['','Startup','Mixer','IMUSensor','Pitch','Radio','Telemetry','Storage','IDLE'];
  const priorities=[0,9,5,8,8,4,2,1,0];
  function emit(us,id,k) {
    v.setUint32(p,us*600,true);
    v.setUint32(p+4,(id<<16)|(priorities[id]<<8)|k,true);
    p+=8;
    if(k===T.CREATE) {
      t.set(new TextEncoder().encode(names[id]),p);p+=16;
      emit(us+1,id,T.READY);
    }
  }
  const start=(time,id)=>emit(time,id,T.IN);
  const block=(time,id)=>emit(time,id,T.BLOCKED);
  const ready=(time,id)=>emit(time,id,T.READY);
  const out=(time,id)=>emit(time,id,T.RUNNABLE);
  emit(0,1,T.CREATE);start(8,1);
  for(let id=2;id<=8;id++) emit(15*id,id,T.CREATE);
  emit(165,1,T.DELETE);start(170,3);block(215,3);start(220,4);block(244,4);
  start(250,2);ready(348,3);out(352,2);start(356,3);block(425,3);
  start(430,2);ready(586,4);block(590,2);start(595,4);block(682,4);
  start(687,5);block(748,5);start(753,6);block(849,6);start(854,7);
  for(let n=1;n<=4;n++) {
    const s=n*1000, old=n===1?7:8;
    ready(s,2);out(s+3,old);start(s+7,2);block(s+115,2);
    let when=s+120;
    if(!(n%2)) {
      ready(when,3);start(when+6,3);ready(when+201,4);block(when+204,3);
      start(when+209,4);block(when+302,4);when+=307;
    }
    if(n===4) {
      ready(when,5);ready(when+2,6);start(when+6,5);block(when+83,5);
      start(when+88,6);block(when+179,6);when+=184;
    }
    if(n===1) {start(when,7);block(when+245,7);when+=250;}
    start(when,8);
  }
  out(4998,8);emit(5000,0,T.END);
  d.add(t.subarray(0,p)); show(d.finish(),'模拟示例 · 非实测',true);
}
function startViewer() {
  const capture=$('capture');
  if(!capture) {
    $('example').onclick=demo;
    demo();
    return;
  }
  // A standalone page always opens its embedded recording, never the demo.
  $('example').textContent='回到本次记录';
  try {
    const spec=JSON.parse(capture.textContent);
    capture.remove();
    const d=new T.Decoder(), chunk=3*1024*1024;
    for(let i=0;i<spec.base64.length;i+=chunk) {
      const binary=atob(spec.base64.slice(i,i+chunk));
      const bytes=new Uint8Array(binary.length);
      for(let j=0;j<bytes.length;++j) bytes[j]=binary.charCodeAt(j);
      d.add(bytes);
    }
    delete spec.base64;
    const actual=d.finish();
    $('example').onclick=()=>{ ++generation; show(actual,spec.name,false,spec); };
    $('example').click();
  } catch(error) {
    $('alert').textContent='无法读取内嵌记录。'+error.message;
    $('example').disabled=true;
  }
}
startViewer();
