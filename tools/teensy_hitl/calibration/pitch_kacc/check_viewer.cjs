'use strict'
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path')
const html=fs.readFileSync(path.join(process.argv[2],'Viewer.html'),'utf8')
let count=0
const ctx=new Proxy({lineTo(x,y){assert.ok(Number.isFinite(x)&&Number.isFinite(y));count++}}, {get:(o,k)=>k in o?o[k]:()=>{}})
class El{
 constructor(){this.style={};this.clientWidth=610;this.clientHeight=230}
 getContext(){return ctx}
 setPointerCapture(){}
 getBoundingClientRect(){return {left:0}}
 append(){}
}
const elements=new Map
const byId=id=>{if(!elements.has(id))elements.set(id,new El());return elements.get(id)}
for(const m of html.matchAll(/<script id="(\w+)" type="application\/octet-stream">([A-Za-z0-9+/=]+)<\/script>/g))byId(m[1]).textContent=m[2]
const datasets=elements.size
global.document={createElement:()=>new El(),getElementById:byId}
global.window={devicePixelRatio:1,addEventListener(){}}
global.location={hash:''}
eval(html.split('<script>').at(-1).split('</script>')[0]+`
assert.equal(plots.length,36)
for(const scenario of Object.keys(cases)){
 location.hash='#'+scenario;route()
 assert.equal(current,scenario)
 assert.equal(data.length,groups[current].length)
 for(let m=2;m<data.length;m++)E('item'+m).onclick()
 for (let b=0;b<3;b++){
  E('board').value=b;E('board').onchange()
  for(let j=0;j<data.length;j++){
   assert.equal(data[j].length,90)
   for (const [item,index] of [[0,1],[1,3+b],[6,18+b],[10,26],[19,41],[30,72+b]])assert.equal(plots[item].lines.find(l=>l.color===j).a,data[j][index])
  }
  assert.equal(plots[3].lines.at(-1).a,data[0][2])
 }
 E('item1').onclick();assert.equal(plots[25].lines.length,data.length-1)
 E('item1').onclick();assert.equal(plots[25].lines.length,data.length)
 for(const p of plots)for(const l of p.lines)assert.equal(l.a.length,l.hz*T)
  point(0);point(T-.002);for(const p of plots)assert(!/NaN|undefined/.test(E('read'+p.i).innerHTML))
  E('focus').onclick();assert.equal(start,cases[scenario][1])
  E('all').onclick();assert.equal(end,T)
  let c=plots[0].c;c.onpointerdown({button:0,clientX:120,pointerId:1});c.onpointermove({clientX:160});c.onpointerup({clientX:230});assert.ok(start>0&&end<T)
  c.ondblclick();assert.equal(start,0)
  E('lo').value=0.012;E('hi').value=0.082;E('zoom').onclick();point(.02);assert.equal(end,.082);E('all').onclick()
}
assert.equal(datasets,Object.values(groups).flat().length)
console.log('PASS '+datasets+' datasets, 3 boards, brush and numeric zoom, native sample counts and '+count+' line segments')
`)
