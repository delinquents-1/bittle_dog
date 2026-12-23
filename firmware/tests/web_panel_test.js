// Execute the real inline browser script with a minimal DOM and simulated fetch.
// No packages, network sockets, or robot access. Run: node firmware/tests/web_panel_test.js
'use strict';
const assert=require('assert'), fs=require('fs'), vm=require('vm'), path=require('path');
const html=fs.readFileSync(path.join(__dirname,'../bittle_bringup/web_panel.h'),'utf8');
const script=html.match(/<script>([\s\S]*?)<\/script>/)[1];
function element(){return {disabled:false,checked:false,textContent:'',value:0,children:[],events:{},
  addEventListener(name,callback){this.events[name]=callback;},appendChild(child){this.children.push(child);}};}
function fixture(){
  const nodes={},events={},requests=[];
  const document={hidden:false,getElementById(id){return nodes[id]||(nodes[id]=element());},
    createElement:element,addEventListener(name,callback){events[name]=callback;}};
  let revision=1,active=true,boot=10,pending=null,failStatus=false,failReset=false;
  const snapshot=()=>({boot,revision,mode:active?'holding':'off',reason:active?'boot_stand':'user_stop',persistent:active,
    remaining_ms:0,voltage:7.5,target:Array(8).fill(1600),commanded:active?Array(8).fill(1600):null,lease:0});
  const context={document,window:{addEventListener(name,callback){events[name]=callback;}},URLSearchParams,
    AbortController:class{constructor(){this.signal={};}abort(){}},setTimeout(){return 1;},clearTimeout(){},console,
    async fetch(url,options){
      requests.push({url,options});
      if(url==='/api/status'&&failStatus)throw new Error('connection lost');
      if(url==='/api/reset'){
        if(failReset)throw new Error('reply lost');
        active=true;revision++;
        const data={...snapshot(),lease:77};
        if(pending)return new Promise(resolve=>{pending.resolve=()=>resolve({ok:true,json:async()=>data});});
        return {ok:true,json:async()=>data};
      }
      if(url==='/api/stop'){active=false;revision++;}
      return {ok:true,json:async()=>snapshot()};
    }};
  vm.createContext(context);vm.runInContext(script,context);
  return {nodes,events,requests,document,context,run:code=>vm.runInContext(code,context),
    blockReset(){pending={};return pending;},setFailStatus(value){failStatus=value;},setFailReset(){failReset=true;},
    reboot(){boot++;active=true;revision=1;},
    snapshot};
}
async function settle(){for(let i=0;i<20;i++)await Promise.resolve();}
async function ready(){const f=fixture();await settle();return f;}
(async()=>{
  const f=await ready();
  assert(!f.nodes.reset.disabled);assert(f.requests.every(r=>r.url==='/api/status'));
  assert.strictEqual(f.nodes.state.textContent,'目标已发送');
  assert(!f.nodes.detail.textContent.includes('120 秒'));
  await f.run('resetPose()');
  assert(f.requests.some(r=>r.url==='/api/reset'));
  assert(!f.nodes.reset.disabled);await f.run('poll()');
  assert(!f.requests.some(r=>r.url==='/api/keep'));
  const beforeHidden=f.requests.length;
  f.document.hidden=true;f.events.visibilitychange();await settle();
  await f.run('poll()');assert.strictEqual(f.requests.length,beforeHidden);
  assert(!f.requests.some(r=>r.url==='/api/stop'));
  f.document.hidden=false;await f.run('poll()');assert(!f.nodes.reset.disabled);
  assert.strictEqual(f.requests.filter(r=>r.url==='/api/reset').length,1);
  // A late reset response after stop must not overwrite the stopped display.
  const race=await ready(), pending=race.blockReset();
  const starting=race.run('resetPose()');await settle();
  await race.run('stop()');pending.resolve();await starting;
  assert.strictEqual(race.nodes.state.textContent,'已停止');
  assert(race.requests.some(r=>r.url==='/api/stop'&&r.options.keepalive));
  await race.run('poll()');assert.strictEqual(race.nodes.state.textContent,'已停止');
  // Disconnect does not drop a stance; reconnect only polls and never resets.
  const lost=await ready();lost.setFailStatus(true);await lost.run('poll()');
  assert(lost.nodes.reset.disabled);assert(!lost.requests.some(r=>r.url==='/api/stop'));
  lost.setFailStatus(false);await lost.run('poll()');
  assert(!lost.nodes.reset.disabled);assert(lost.requests.every(r=>r.url==='/api/status'));
  const reset=await ready();reset.reboot();await reset.run('poll()');
  assert(reset.nodes.message.textContent.includes('开机站立'));
  assert(reset.requests.every(r=>r.url==='/api/status'));
  const failed=await ready();failed.setFailReset();await failed.run('resetPose()');
  assert(failed.nodes.message.textContent.includes('复位未收到确认'));
  assert(!failed.requests.some(r=>r.url==='/api/stop'));
  console.log('PASS: real panel JS; boot stance status; explicit reset; no heartbeat/hidden/disconnect stop; explicit stop; late reply barrier; read-only reconnect/reboot');
})().catch(error=>{console.error(error);process.exitCode=1;});
