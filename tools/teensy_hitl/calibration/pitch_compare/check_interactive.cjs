'use strict'
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path')
const html=fs.readFileSync(path.join(process.argv[2],'Compare.html'),'utf8')
let count=0
const ctx=new Proxy({lineTo(x,y){assert.ok(Number.isFinite(x)&&Number.isFinite(y));count++}}, {get:(o,k)=>k in o?o[k]:()=>{}})
class El{
 constructor(){this.clientWidth=610;this.clientHeight=230}
 getContext(){return ctx}
 setPointerCapture(){}
 getBoundingClientRect(){return {left:0}}
 append(){}
}
const elements=new Map
const byId=id=>{if(!elements.has(id))elements.set(id,new El());return elements.get(id)}
for(const m of html.matchAll(/<script id="(\w+)" type="application\/octet-stream">([A-Za-z0-9+/=]+)<\/script>/g))byId(m[1]).textContent=m[2]
assert.equal(elements.size,12)
global.document={createElement:()=>new El(),getElementById:byId}
global.window={devicePixelRatio:1,addEventListener(){}}
global.location={hash:''}
byId('board').value=0
eval(html.split('<script>').at(-1).split('</script>')[0]+`
assert.equal(plots.length,7)
for(const scenario of Object.keys(cases)){
 location.hash='#'+scenario;route()
 assert.equal(current,scenario)
 assert.equal(runs.length,3)
 for(let b=0;b<3;b++){
  E('board').value=b;show()
  assert.equal(plots[0].lines[0].a,runs[0][4+b])
  assert.equal(plots[3].lines[2].a,runs[2][16+b])
  assert.equal(plots[5].lines[1].a,runs[1][3])
  for(const p of plots)for(const l of p.lines)assert.equal(l.a.length,l.hz*T)
  point(0);point(T-.002);assert(!E('read0').innerHTML.includes('NaN'))
  E('focus').onclick();assert.equal(start,cases[scenario][1])
  E('all').onclick();assert.equal(end,T)
  let c=plots[0].c;c.onpointerdown({button:0,clientX:120,pointerId:1});c.onpointermove({clientX:160});c.onpointerup({clientX:230});assert.ok(start>0&&end<T)
  c.ondblclick();assert.equal(start,0)
  E('lo').value=0.012;E('hi').value=0.082;E('zoom').onclick();point(.02);assert.equal(end,.082);E('all').onclick()
 }
}
console.log('PASS 12 traces, 3 boards, brush and numeric zoom, native sample counts and '+count+' line segments')
`)
