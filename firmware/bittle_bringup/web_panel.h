#pragma once

static const char WEB_PANEL[] PROGMEM = R"BITTLE(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#152e32"><title>Bittle 控制台</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2ef;color:#152e32;font-family:system-ui,-apple-system,"Microsoft YaHei",sans-serif}
main{max-width:560px;margin:auto;padding:28px 20px 40px}.top{display:flex;justify-content:space-between;align-items:center}
h1{font-size:30px;margin:6px 0}small,.muted{color:#526b6d;font-size:14px}.badge{border-radius:20px;background:#dce5e0;padding:6px 12px;font-size:13px}
.card{background:white;border:1px solid #d9e3dc;border-radius:20px;padding:22px;margin-top:20px}.stats{display:flex;justify-content:space-between;gap:12px}
.value{font-size:28px;font-weight:650;margin-top:6px}#detail{display:block;margin-top:18px;line-height:1.7}
button{width:100%;min-height:60px;border:0;border-radius:14px;font:600 21px system-ui;cursor:pointer;touch-action:manipulation}
#reset{background:#1d6f62;color:white;margin-top:18px}button:disabled{opacity:.42;cursor:default}#stop{background:#b82e33;color:white;margin-top:14px}
.note{font-size:14px;line-height:1.7}
#message{min-height:24px;color:#9a3333;line-height:1.6;margin:12px 0 0}details{margin-top:22px}summary{cursor:pointer;font-size:14px}
table{width:100%;font-size:14px;border-collapse:collapse;margin-top:12px}td,th{padding:8px;text-align:right;border-bottom:1px solid #e2e9e5}td:first-child,th:first-child{text-align:left}
</style></head><body><main>
<div class="top"><div><small>BITTLE · 本地遥控</small><h1>站姿复位</h1></div><span id="connection" class="badge">连接中</span></div>
<p class="muted">开机自动恢复站立初始态，点击复位可再次恢复。</p>
<section class="card"><div class="stats"><div><small>电池电压</small><div id="battery" class="value">-- V</div></div>
<div><small>控制状态</small><div id="state" class="value">读取中</div></div></div>
<small id="detail">正在读取站立初始态的输出状态。</small></section>
<section class="card"><p class="note">上电及复位会直接驱动八个舵机到站立姿态。请支撑机身并留出关节活动空间；实际速度由舵机决定，可能较快移动。复位也会结束串口调试并恢复站姿。</p>
<button id="reset" disabled>复位 · 恢复站立姿态</button><button id="stop">停止 · 关闭舵机 PWM</button>
<p id="message" role="status" aria-live="polite"></p><p class="note muted">站姿持续保持，手机断线、锁屏或关闭页面不会停止。点击停止才关闭 PWM；停止后机身可能失去支撑，请托住。停止按钮不切断电源，主控重启会再次自动站立。</p></section>
<details><summary>查看姿态脉宽（非实测角度）</summary><table><thead><tr><th>接口</th><th>目标 μs</th><th>当前指令 μs</th></tr></thead><tbody id="joints"></tbody></table></details>
</main><script>
'use strict';
const el = id => document.getElementById(id);
let status = null, epoch = 0, busy = false, timer = null, fresh = false;
const labels = {off:'已停止',holding:'目标已发送',manual:'串口控制'};
const reasons = {boot:'正在初始化',boot_stand:'开机站立目标已发送，持续保持，实际姿态需观察',
reset_stand:'站姿复位目标已发送，持续保持，实际姿态需观察',target_commanded:'正在保持目标输出，实际姿态需观察',
user_stop:'已停止输出',serial_stop:'串口已停止输出',heartbeat_timeout:'连接心跳超时，已停止',
wifi_disconnected:'手机连接断开，已停止',session_timeout:'本次控制已满 120 秒，已停止',
pwm_attach_failed:'舵机 PWM 初始化失败，已停止',pwm_write_failed:'舵机 PWM 写入失败，已停止'};
function buttons(){el('reset').disabled=!fresh||busy||!status||document.hidden;}
function render(s){
  status=s; fresh=true; el('connection').textContent='已连接';
  el('battery').textContent=s.voltage===null?'-- V':s.voltage.toFixed(2)+' V';
  el('state').textContent=labels[s.mode]||s.mode;
  el('detail').textContent=(reasons[s.reason]||s.reason)+(s.mode==='holding'&&!s.persistent?'；兼容模式剩余 '+Math.ceil(s.remaining_ms/1000)+' 秒。':'');
  el('joints').textContent='';
  for(let i=0;i<8;i++){
    const row=document.createElement('tr');
    ['H'+(i+1),s.target[i],s.commanded?s.commanded[i]:'--'].forEach(value=>{
      const cell=document.createElement('td');cell.textContent=value;row.appendChild(cell);
    });el('joints').appendChild(row);
  }
  buttons();
}
function actionBody(confirm=false){return new URLSearchParams({boot:status?status.boot:0,revision:status?status.revision:0,lease:0,confirm:confirm?1:0}).toString();}
async function request(path,body,keepalive=false){
  const abort=new AbortController(), timeout=setTimeout(()=>abort.abort(),1200);
  try{
    const response=await fetch(path,{method:body===undefined?'GET':'POST',cache:'no-store',signal:abort.signal,keepalive,
      headers:body===undefined?{}:{'Content-Type':'text/plain','X-Bittle-Control':'1'},body});
    const data=await response.json();
    if(!response.ok)throw new Error(data.error||'设备拒绝操作');
    return data;
  }finally{clearTimeout(timeout);}
}
async function stop(reason='已请求停止'){
  const current=++epoch;busy=false;fresh=false;buttons();el('message').textContent=reason;
  // Independent request: do not wait behind a pending stand or heartbeat.
  try{
    const data=await request('/api/stop',actionBody(),true);
    if(current===epoch&&!document.hidden){render(data);el('message').textContent='PWM 已关闭，请保持机身支撑。';}
  }catch(error){if(current===epoch)el('message').textContent='停止未收到确认，站姿可能仍在保持，请使用实体电源开关。';}
}
async function resetPose(){
  if(el('reset').disabled)return;
  const current=++epoch, body=actionBody(true);busy=true;buttons();el('message').textContent='正在恢复站立姿态…';
  try{
    const data=await request('/api/reset',body);
    if(current!==epoch)return;
    render(data);el('message').textContent='站立目标已发送，实际是否到位请观察。';
  }catch(error){if(current===epoch){fresh=false;el('message').textContent='复位未收到确认，请观察实物状态并等待连接恢复；'+error.message;}}
  finally{if(current===epoch){busy=false;buttons();}}
}
async function poll(){
  if(document.hidden){timer=setTimeout(poll,500);return;}
  const current=epoch;
  try{
    if(!busy){
      const data=await request('/api/status');
      if(current===epoch){
        if(status&&status.boot!==data.boot){el('message').textContent='主控已重启，开机站立已重新执行，请检查供电和实物姿态。';}
        render(data);
      }
    }
  }catch(error){
    if(current===epoch){fresh=false;el('connection').textContent='连接失效';buttons();el('message').textContent='连接失效，站姿仍会保持；需要停止请使用实体电源开关。';}
  }finally{timer=setTimeout(poll,500);}
}
el('reset').addEventListener('click',resetPose);el('stop').addEventListener('click',()=>stop());
document.addEventListener('visibilitychange',()=>{buttons();});
poll();
</script></body></html>)BITTLE";
