// CFT1 decoder. The same code drives the offline viewer and node regression tests.
'use strict';
const SchedulerTrace = (() => {
  const CREATE=1, READY=2, IN=3, RUNNABLE=4, BLOCKED=5, DELETE=6, GAP=7, END=8;
  const labels=['','创建','就绪','切入','切出 · 仍就绪','切出 · 阻塞','删除','缺口','结束'];
  const running=k=>k===IN;
  const waiting=k=>k===RUNNABLE || k===READY;
  // Legacy names and the 16-byte CFT1 prefix of AirspeedBasedControl.
  const taskNames=new Map([
    ['Parameter','Parameters'],['FlightMgr','Flight Mode Manager'],
    ['IMU','IMUSensor'],['AirSensor','AirspeedSensor'],
    ['Control','ImuBasedControl'],['Airspeed','AirspeedBasedControl'],
    ['AirspeedBasedCon','AirspeedBasedControl']
  ]);

  class Lane {
    constructor(id,name,priority) {
      this.id=id; this.name=name; this.priority=priority;
      this.n=0; this.count=0; this.total=0; this.deleted=false;
      this.t=new Float64Array(1024); this.k=new Uint8Array(1024);
    }
    append(time,kind) {
      if (kind===CREATE) this.createdAt=time;
      if (kind===DELETE) this.deletedAt=time;
      if (this.n===this.t.length) {
        const t=new Float64Array(this.n*2), k=new Uint8Array(this.n*2);
        t.set(this.t); k.set(this.k); this.t=t; this.k=k;
      }
      if (kind===DELETE) this.deleted=true;
      if (kind===IN) ++this.count;
      if (this.n && running(this.k[this.n-1]) && kind!==GAP && kind!==END)
        this.total+=time-this.t[this.n-1];
      this.t[this.n]=time; this.k[this.n++]=kind;
    }
    // Index at or immediately preceding time.
    at(time) {
      let lo=0, hi=this.n;
      while (lo<hi) {
        const mid=(lo+hi)>>>1;
        if (this.t[mid]<=time) lo=mid+1; else hi=mid;
      }
      return lo-1;
    }
    // Group all runnable slices up to the next blocking switch or deletion.
    activation(index) {
      if (index<0 || index>=this.n || this.k[index]>=GAP) return null;
      if (this.lastActivation && index>=this.lastActivation.begin &&
          index<this.lastActivation.next && this.k[index]!==BLOCKED && this.k[index]!==DELETE)
        return this.lastActivation;
      let begin=index;
      while (begin && [IN,RUNNABLE].includes(this.k[begin]) &&
             [READY,IN,RUNNABLE].includes(this.k[begin-1])) --begin;
      if (![READY,RUNNABLE,IN].includes(this.k[begin])) return null;
      const ready=this.k[begin]===READY ? this.t[begin] : null;
      let start=null, stop=null, cpu=0, slices=0, i=begin, reason=0;
      for (; i<this.n; ++i) {
        const k=this.k[i];
        if (k===IN) {
          if (start===null) start=this.t[i];
          if ([BLOCKED,RUNNABLE,DELETE].includes(this.k[i+1])) {
            cpu+=this.t[i+1]-this.t[i]; ++slices;
          }
        }
        if (k===BLOCKED || k===DELETE) {
          reason=k; stop=this.t[i]; ++i; break;
        }
        if (k>=GAP || (i>begin && k===READY)) break;
      }
      return this.lastActivation={begin,next:i,ready,start,stop,cpu,slices,reason,
        wait:ready!==null && start!==null ? start-ready : null,
        complete:ready!==null && stop!==null && start!==null};
    }
    *activations() {
      for(let i=0;i<this.n;) {
        const a=this.activation(i);
        if (!a) {++i;continue;}
        yield a;
        i=Math.max(i+1,a.next);
      }
    }
  }

  class Decoder {
    constructor() {
      this.hz=0; this.last=null; this.cycles=0; this.time=0;
      this.tasks=new Map(); this.records=0; this.drops=0; this.gaps=[];
      this.ended=false; this.tail=new Uint8Array(0);
    }
    add(bytes) {
      if (this.tail.length) {
        const all=new Uint8Array(this.tail.length+bytes.length);
        all.set(this.tail); all.set(bytes,this.tail.length); bytes=all;
      }
      const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.length);
      let p=0;
      if(!this.hz) {
        if(bytes.length<512) { this.tail=bytes.slice(); return; }
        if(view.getUint32(0,true)!==0x31544643) throw Error('文件头不匹配，请选择 Teensy 导出的 traceNNN.bin。');
        this.hz=view.getUint32(4,true);
        if(!this.hz) throw Error('文件头中的时钟频率无效。');
        p=512;
      }
      while(p+8<=bytes.length) {
        if(this.ended) throw Error('结束标记后存在额外记录，请检查文件。');
        const cycles=view.getUint32(p,true), info=view.getUint32(p+4,true);
        const k=info&255, id=info>>>16, priority=(info>>>8)&255;
        if(k===CREATE && p+24>bytes.length) break;
        if(k<CREATE || k>END) throw Error('事件类型无效，记录序号 '+(this.records+1)+'。');
        const previous=this.time;
        if(this.last!==null) this.cycles+=(cycles-this.last)>>>0;
        this.last=cycles; this.time=this.cycles*1e6/this.hz;
        ++this.records; p+=8;
        if(k===GAP || k===END) {
          if(k===GAP) {
            this.drops+=info>>>8;
            this.gaps.push([previous,this.time,info>>>8]);
          } else this.ended=true;
          for(const lane of this.tasks.values()) {
            if(!lane.deleted) lane.append(previous,k);
          }
          continue;
        }
        if(k===CREATE) {
          const name=String.fromCharCode(...bytes.subarray(p,p+16)).split('\0')[0];
          p+=16;
          if(this.tasks.has(id)) throw Error('任务编号重复，请检查文件。');
          this.tasks.set(id,new Lane(id,taskNames.get(name) ?? name,priority));
        }
        if(!this.tasks.has(id)) this.tasks.set(id,new Lane(id,'Task '+id,priority));
        const lane=this.tasks.get(id);
        // vTaskDelete(NULL) reports deletion before its final switch out.
        if(lane.deleted) continue;
        const prev=lane.k[lane.n-1];
        // The kernel can reinsert an already runnable task after a priority change.
        if(k===READY && (running(prev)||waiting(prev))) continue;
        lane.append(this.time,k);
      }
      this.tail=bytes.slice(p);
    }
    current(t) {
      for (const lane of this.lanes) {
        const i=lane.at(t);
        if (i>=0 && lane.k[i]===IN && lane.k[i+1]<GAP) return lane;
      }
      return null;
    }
    finish() {
      if (!this.hz || !this.records) throw Error('文件没有完整的调度事件。');
      this.lanes=Array.from(this.tasks.values()).sort((a,b)=>b.priority-a.priority || a.id-b.id);
      if(!this.lanes.length) throw Error('记录中没有任务。');
      this.partial=!this.ended || !!this.tail.length;
      return this;
    }
  }

  function *csv(trace) {
    yield 'task_id,task,priority_at_creation,ready_us,first_in_us,finish_us,wait_us,running_us,elapsed_us,slices,complete,end_event\r\n';
    const fmt=v=>v===null?'':v.toFixed(3);
    for(const task of trace.lanes) {
      const name=task.name.replace(/[^a-zA-Z0-9_. -]/g,'_').replace(/^-/, '_');
      for(const a of task.activations()) {
        yield [task.id,name,task.priority,fmt(a.ready),fmt(a.start),fmt(a.stop),fmt(a.wait),
          fmt(a.cpu),a.complete?fmt(a.stop-a.ready):'',a.slices,+a.complete,
          a.reason===DELETE?'delete':a.reason===BLOCKED?'block':'partial'].join(',')+'\r\n';
      }
    }
  }
  // Raw CFT1 has no flight-mode flags or notification IDs. Offer only landmarks
  // that can be derived from the observed, complete scheduling intervals.
  function landmarks(trace) {
    const one=name=>{
      const matches=trace.lanes.filter(lane=>lane.name===name);
      if(matches.length===1) return matches[0];
    };
    const imu=one('IMUSensor'), control=one('ImuBasedControl'), mixer=one('Mixer'), storage=one('Storage');
    const since=one('Startup')?.deletedAt ?? 0, marks=[];
    function add(label,lane,a,span) {
      if(!a) return;
      marks.push({label, task_id:lane.id, index:lane.at(a.start), span_us:span});
    }
    function downstream(a,lane) {
      if(!a || !lane) return;
      let result;
      for(let i=lane.at(a.stop);i>=0 && lane.t[i]>=a.start;--i) {
        if(lane.k[i]!==READY) continue;
        if(result) return;
        result=lane.activation(i);
      }
      if(result?.complete) return result;
    }
    let first, wait, chain, duration=0, longest;
    if(imu) for(const a of imu.activations()) {
      if(!a.complete) continue;
      first ??= a;
      if(a.ready<since || a===first) continue;
      if(!wait || a.wait>wait.wait) wait=a;
      const last=downstream(downstream(a,control),mixer);
      if(last && last.stop-a.ready>duration) {
        chain=a; duration=last.stop-a.ready;
      }
    }
    if(storage) for(const a of storage.activations()) {
      if(a.complete && a.ready>=since && (!longest || a.stop-a.ready>longest.stop-longest.ready))
        longest=a;
    }
    add('首次 IMUSensor',imu,first,700);
    add('最长控制候选',imu,chain,Math.max(280,duration*1.5));
    if(wait) add('IMUSensor 首次等待最长',imu,wait,Math.max(280,(wait.stop-wait.ready)*1.5));
    if(longest) add('Storage 总耗时最长',storage,longest,Math.max(1000,(longest.stop-longest.ready)*1.25));
    return {marks,focus:chain ? 1 : 0};
  }
  return {Decoder,labels,running,waiting,csv,landmarks,CREATE,READY,IN,RUNNABLE,BLOCKED,DELETE,GAP,END};
})();
if(typeof module!=='undefined') module.exports=SchedulerTrace;
