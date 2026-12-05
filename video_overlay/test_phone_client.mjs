// Deterministic client checks. Node is a development-test tool, not an app dependency.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const script=fs.readFileSync(new URL('./phone.html',import.meta.url),'utf8').match(/<script>([\s\S]*?)<\/script>/)[1];
const flush=async()=>{for(let i=0;i<20;i++)await Promise.resolve();};

async function fixture(phase='complete'){
 let now=0,id=0;
 const timers=new Map(),images=[],elements={};
 for(const name of ['connection','replay','phase','view','status','wheel','speed','frame'])
  elements[name]={hidden:name==='connection',disabled:name==='replay',textContent:'',dataset:{},getContext:()=>({drawImage(){}})};
 const backend={available:true,imageHang:false,stateRequests:0,
  state:{phase,count:1,latest:{index:0,time_s:0,duration_s:.04,status:'PARTIAL',wheel:'49.3',speed:'25.0'}}};
 const timeout=(fn,ms=0)=>{const key=++id;timers.set(key,{at:now+ms,fn});return key;};
 const interval=(fn,ms)=>{const key=++id;timers.set(key,{at:now+ms,fn,interval:ms});return key;};
 class FakeImage{
  naturalWidth=960;naturalHeight=540;
  set src(value){if(!value)return;this.requested=value;this.lateLoad=this.onload;images.push(this);
   if(!backend.imageHang)timeout(()=>this.onload?.(),1);}
 }
 const context=vm.createContext({
  document:{getElementById:name=>elements[name],addEventListener(){}},window:{addEventListener(){}},
  performance:{now:()=>now},Date:{now:()=>1_800_000_000_000+now},Image:FakeImage,AbortController,
  setTimeout:timeout,clearTimeout:key=>timers.delete(key),setInterval:interval,
  fetch(path){if(path==='/state')backend.stateRequests++;
   // A dead server can leave TCP/fetch pending indefinitely, ignoring abort.
   if(!backend.available)return new Promise(()=>{});
   const body=path==='/state'?backend.state:[backend.state.latest];
   return Promise.resolve({ok:true,json:()=>Promise.resolve(JSON.parse(JSON.stringify(body)))});}
 });
 vm.runInContext(script,context);
 async function tick(ms){const end=now+ms;await flush();
  for(;;){let selected;
   for(const [key,timer] of timers)if(timer.at<=end&&(!selected||timer.at<selected[1].at))selected=[key,timer];
   if(!selected)break;
   const [key,timer]=selected;now=timer.at;timers.delete(key);
   if(timer.interval)timers.set(key,{...timer,at:now+timer.interval});
   timer.fn();await flush();
  }now=end;await flush();}
 await tick(100);
 return {backend,elements,images,tick,now:()=>now};
}

const tests={
 async 'normal end remains connected with Replay available'(){
  const f=await fixture();await f.tick(6000);
  assert.equal(f.elements.connection.hidden,true);
  assert.equal(f.elements.replay.disabled,false);
  assert.match(f.elements.phase.textContent,/Replay finished/);
 },
 async 'never-settling state requests cannot suppress the watchdog'(){
  const f=await fixture(),frame=f.elements.view.dataset.frame;
  f.backend.available=false;await f.tick(3200);
  assert.equal(f.elements.connection.hidden,false);
  assert.equal(f.elements.connection.textContent,'Connection lost — last frame shown');
  assert.equal(f.elements.replay.disabled,true);
  assert.equal(f.elements.phase.textContent,'Reconnect to the computer to resume viewing.');
  assert.equal(f.elements.view.dataset.frame,frame);
  assert.ok(f.backend.stateRequests>=3,'timeouts allow fresh heartbeat attempts');
 },
 async 'image stalls do not block independent connection checks'(){
  const f=await fixture('analyzing');
  f.backend.imageHang=true;f.backend.state.latest.index=1;
  await f.tick(300);f.backend.available=false;await f.tick(3200);
  assert.equal(f.elements.connection.hidden,false);
  assert.equal(f.elements.view.dataset.frame,0);
 },
 async 'an image error alone is not a server disconnect'(){
  const f=await fixture('analyzing');f.backend.imageHang=true;f.backend.state.latest.index=1;
  await f.tick(6000);
  assert.equal(f.elements.connection.hidden,true);
  assert.ok(f.backend.stateRequests>10);
 },
 async 'recovery restores replay without a page reload'(){
  const f=await fixture();f.backend.available=false;await f.tick(3200);
  assert.equal(f.elements.connection.hidden,false);
  f.backend.available=true;await f.tick(2000);
  assert.equal(f.elements.connection.hidden,true);
  assert.equal(f.elements.replay.disabled,false);
  assert.equal(f.elements.view.dataset.frame,0);
 },
 async 'late image callbacks cannot overwrite the loss state or last frame'(){
  const f=await fixture('analyzing');f.backend.imageHang=true;f.backend.state.latest.index=1;
  await f.tick(300);const stale=f.images.at(-1).lateLoad;
  f.backend.available=false;await f.tick(3200);stale();await f.tick(10);
  assert.equal(f.elements.connection.hidden,false);
  assert.equal(f.elements.view.dataset.frame,0);
  assert.equal(f.elements.phase.textContent,'Reconnect to the computer to resume viewing.');
 }
};
for(const [name,test] of Object.entries(tests)){await test();console.log('PASS:',name);}
console.log(`${Object.keys(tests).length} client tests passed.`);
