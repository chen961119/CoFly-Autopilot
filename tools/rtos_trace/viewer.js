'use strict';
const T=SchedulerTrace, $=id=>document.getElementById(id);
const canvas=$('canvas'), c=canvas.getContext('2d');
const topPad=36, row=36, label=156;
let data, source, span, left, cursor, width, selected, playing=false, lastTick=0, drag=null, generation=0;
const clamp=(x,min,max)=>Math.max(min,Math.min(x,max));
const us=x=>x==null?'—':x.toFixed(2)+' µs';
const stamp=t=>Math.abs(t)>=1e6?(t/1e6).toFixed(5)+' s':(t/1000).toFixed(3)+' ms';
const plot=()=>width-label-13;
const toX=t=>label+(t-left)*plot()/span;
const toTime=x=>left+(x-label)*span/plot();
const length=()=>Math.max(data.time,1);

function show(trace,name,demo=false) {
  pause(); data=trace; source=name; selected=null; left=0; cursor=demo?300:0;
  span=Math.min(length(),demo?5000:20000);
  $('source').textContent=name;
  $('status').textContent=data.lanes.length+' 个线程　'+data.records.toLocaleString()+' 个事件　'+
    stamp(data.time)+'　'+(data.hz/1e6)+' MHz　丢失 '+data.drops.toLocaleString();
  const warnings=[];
  if(data.partial) warnings.push('缺少完整结束标记，仅显示可验证的切片。');
  if(data.drops) warnings.push('存在 '+data.gaps.length+' 个记录缺口，缺口两侧的激活分开处理。');
  $('alert').textContent=warnings.join(' ');
  const lane=data.lanes.find(r=>r.name===(demo?'Mixer':'Startup')) || data.lanes[0];
  const index=lane.k.subarray(0,lane.n).indexOf(T.IN);
  if(index>=0) selected={lane,index};
  resize(); detail();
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
  c.fillStyle='#546b80';c.fillText('线程',15,23);c.fillText('优先级',103,23);
  for(let i=0;i<data.lanes.length;i++) {
    const lane=data.lanes[i], y=topPad+row*i;
    c.fillStyle=selected?.lane===lane?'#e5f5f3':i%2?'#f8fafc':'#ffffff'; c.fillRect(0,y,width,row);
    c.fillStyle='#173146';c.font='600 13px Consolas, monospace';c.fillText(lane.name,15,y+23,98);
    c.fillStyle='#63778a';c.font='12px Consolas, monospace';c.fillText(lane.priority,118,y+22);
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
  $('window').textContent='可见区间　'+stamp(left)+' – '+stamp(left+span);
  $('position').textContent=stamp(cursor); $('scrub').value=Math.round(1e6*cursor/length());
}
function detail() {
  const lane=selected?.lane, i=selected?.index, a=lane?.activation(i);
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
    '　全程切入 '+lane.count.toLocaleString()+' 次，累计运行 '+stamp(lane.total);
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
  if(!target) {tip.style.display='none';return;}
  const {lane,index:i}=target, k=lane.k[i];
  tip.textContent=lane.name+'　'+T.labels[k]+'\n'+us(lane.t[i])+
    ((T.running(k)||T.waiting(k)) && lane.k[i+1]<T.GAP?'　持续 '+us(lane.t[i+1]-lane.t[i]):'');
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
  const names=['','Startup','Mixer','IMU','Pitch','Radio','Telemetry','Storage','IDLE'];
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
$('example').onclick=demo;
demo();
