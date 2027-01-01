// Run with node deploy/test_preview_bursts.cjs from the repository root.
// Simulate asynchronous decoder output followed by 60 Hz browser repaints.
const fs=require('fs'),s=fs.readFileSync('stm32-debug-console-v2.html','utf8');
const assert=require('node:assert/strict');
let resets=0,draws=0,closed=0,decoded=0,raf=[],now=0,decoder;
const performance={now:()=>now},requestAnimationFrame=fn=>raf.push(fn),cancelAnimationFrame=()=>{};
const document={createElement:()=>({style:{},getContext:()=>({drawImage(){draws++}}),remove(){}})};
const frameDelay=()=>0,fetch=async()=>({ok:true,headers:{get:k=>k==='X-Frame-Time'?'ms':'avc1-annexb'}});
const EncodedVideoChunk=class{constructor(d){Object.assign(this,d)}};
const VideoDecoder=class{
 constructor(o){decoder=this;this.output=o.output;this.pending=[]}
 get decodeQueueSize(){return this.pending.length}
 configure(){}
 decode(chunk){this.pending.push(chunk)}
 reset(){this.pending=[];resets++}
 close(){}
 drain(){for(const c of this.pending){decoded++;this.output({timestamp:c.timestamp,close(){closed++},displayWidth:320,displayHeight:240})}this.pending=[]}
};
const el={decoded:0,maxGap:0,resets:0,received:0,frames:0,querySelector:()=>({prepend(){}})};
async function readLiveFrames(body,sig,display,timed,received,access){
 for(let i=1;i<=120;i++){
  if(gap&&i===5)continue;
  const p=new Uint8Array(8);new DataView(p.buffer).setUint32(0,i);p[6]=1;p[7]=(i-1)%12===0?5:1;
  received();access(p,1000+i*83);
  if(i%burst===0){decoder.drain();now+=stall;for(let j=0;j<burst*5;j++){now+=16.67;const a=raf;raf=[];for(const fn of a)fn(now)}}
 }
}
const previewCanvas=eval('('+s.slice(s.indexOf('function previewCanvas('),s.indexOf('async function previewWorker('))+')');
const play=eval('('+s.slice(s.indexOf('async function playHD('),s.indexOf('function feedHTTP('))+')');
let gap=false,burst,stall=0;
async function run(){
 for(burst of [1,2,6,8,12,1]){
  gap=now>0&&burst===1;
  resets=draws=closed=decoded=0;
  Object.assign(el,{frames:0,received:0,decoded:0,resets:0});
  await play(el,'front','stream',new AbortController().signal,{}, {},()=>{});
  assert.equal(closed,decoded);
  assert.equal(resets,gap?1:0);
  assert.equal(decoded,gap?112:120);
  assert.equal(draws,gap?112:120/burst*Math.min(burst,3));
  assert.equal(el.frames,draws);
  console.log({burst,gap,decoded,draws,resets});
 }
 gap=false;burst=3;stall=150;
 resets=draws=closed=decoded=0;
 const stamps=[];
 await play(el,'down','overlay',new AbortController().signal,{},null,
  stamp=>stamps.push(stamp),document.createElement('canvas'));
 assert.deepEqual(stamps,Array.from({length:40},(_,i)=>1000+(i+1)*3*83));
 assert.equal(closed,120);
 assert.equal(resets,0);
 console.log({stall,decoded,draws,closed});
}
run().catch(e=>{console.error(e);process.exitCode=1});
