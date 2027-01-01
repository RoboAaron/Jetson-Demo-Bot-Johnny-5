#pragma once
/* The page the phone loads. %KEY% is filled in when it is sent. Tested by tests/test_phone_page.py. */
static const char PAGE[] = R"PAGE(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Johnny-5</title>
<style>
*{box-sizing:border-box;margin:0;-webkit-tap-highlight-color:transparent}
html,body{height:100%;overflow:hidden;overscroll-behavior:none;touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
body{background:#14181d;color:#e8ecf0;font:16px/1.35 system-ui,sans-serif;display:flex;flex-direction:column;gap:12px;
padding:max(12px,env(safe-area-inset-top)) max(16px,env(safe-area-inset-right)) max(12px,env(safe-area-inset-bottom)) max(16px,env(safe-area-inset-left))}
header{display:flex;flex-wrap:wrap;gap:4px 16px;align-items:baseline}
#state{font-weight:600;font-size:18px;color:#ffb454}
#state.ok{color:#6fd08c}
.info{color:#a4afba;font-variant-numeric:tabular-nums}
.note{color:#a4afba;font-size:14px}
#pad{flex:1;min-height:0;display:grid;gap:12px;grid-template:1fr 1fr/1fr 1fr 1fr;grid-template-areas:"l f r" "l b r"}
button{font:600 19px system-ui,sans-serif;color:inherit;border:2px solid #3a4652;background:#222a32;border-radius:14px;touch-action:none}
button.on{background:#2c7be5;border-color:#8dbbff}
#pad.off button{opacity:.4}
#kill{min-height:60px;background:#5b1d1d;border-color:#b84a4a;font-size:17px}
#kill.on{background:#d33a3a}
</style></head><body>
<header><span id="state">Connecting</span><span class="info" id="batt">Battery: no data</span><span class="info" id="delay"></span></header>
<p class="note">Not floor tested. When wired to the robot, these buttons are live.</p>
<div id="pad" class="off">
<button data-w="500" style="grid-area:l">Turn left</button>
<button data-v="100" style="grid-area:f">Forward</button>
<button data-v="-100" style="grid-area:b">Back</button>
<button data-w="-500" style="grid-area:r">Turn right</button>
</div>
<button id="kill">Hold for motors off (robot falls)</button>
<script>
const KEY='%KEY%',$=s=>document.querySelector(s),held=new Map();
let ws=null,ready=false,count=0,heard=0,killTimer=0,retry=0,stalledUntil=0;
const now=()=>Math.round(performance.now());
function show(text,ok){$('#state').textContent=text;$('#state').className=ok?'ok':'';$('#pad').className=ok?'':'off'}
function paint(){const on=new Set(held.values());document.querySelectorAll('#pad button').forEach(b=>b.classList.toggle('on',on.has(b)))}
function letGo(id){if(held.delete(id)){paint();send()}}
function letGoAll(){clearTimeout(killTimer);$('#kill').className='';if(held.size){held.clear();paint();send()}}
function send(){
  if(!ready||ws.readyState!==1)return;
  let v=0,w=0;
  for(const b of new Set(held.values())){v+=+(b.dataset.v||0);w+=+(b.dataset.w||0)}
  if(held.size){
    let drop=false;
    for(const[id,b]of[...held]){
      if((v===0&&b.dataset.v)||(w===0&&b.dataset.w)){held.delete(id);drop=true}
    }
    if(drop)paint();
  }
  if((v||w)&&ws.bufferedAmount>0)return;   // Wi-Fi is stuck: do not queue up movement
  if(v||w)count++;
  ws.send(`D,${count},${now()},${v},${w}`);
}
function connect(){
  clearTimeout(retry);
  if(document.hidden||ws&&ws.readyState<2)return;
  show('Connecting');
  const s=ws=new WebSocket(`ws://${location.host}/ws`);
  s.onopen=()=>{heard=now();s.send('H,'+KEY)};
  s.onmessage=e=>{
    if(s!==ws)return;
    heard=now();
    const f=e.data.split(',');
    if(f[0]==='OK'){ready=true;send()}
    else if(f[0]==='N'){location.reload()}
    else if(f[0]==='B'){letGoAll();show('Someone else is driving')}
    else if(f[0]==='H'){stalledUntil=now()+2500;held.clear();paint();show('Signal stalled — let go and press again')}
    else if(f[0]==='S'){
      if(now()>=stalledUntil)show('Connected',true);
      $('#delay').textContent=`Delay: ${now()-f[1]} ms`;
      $('#batt').textContent=f[2]==='-'?'Battery: no data':`Battery: ${f[2]} V${f[3]==='3'?', critical':f[3]==='2'?', low':''}${f[4]==='1'?', motors on':', motors off'}`;
    }
  };
  s.onclose=()=>{if(s!==ws)return;ready=false;letGoAll();show('Not connected');$('#delay').textContent='';retry=setTimeout(connect,1000)};
}
function hangUp(){letGoAll();ready=false;clearTimeout(retry);if(ws){const s=ws;ws=null;s.close()}show('Paused')}
document.querySelectorAll('#pad button').forEach(b=>b.addEventListener('pointerdown',e=>{
  if(b.hasPointerCapture(e.pointerId))b.releasePointerCapture(e.pointerId);
  if(!ready||e.button)return;
  if(stalledUntil){stalledUntil=0;show('Connected',true)}
  held.set(e.pointerId,b);paint();send();
}));
addEventListener('pointermove',e=>{
  const b=held.get(e.pointerId);
  if(b&&document.elementFromPoint(e.clientX,e.clientY)!==b)letGo(e.pointerId);
});
addEventListener('pointerup',e=>letGo(e.pointerId));
addEventListener('pointercancel',e=>letGo(e.pointerId));
$('#kill').addEventListener('pointerdown',()=>{
  $('#kill').className='on';
  killTimer=setTimeout(()=>{for(let i=0;i<3;i++)setTimeout(()=>{if(ready&&ws.readyState===1)ws.send('K')},i*50)},500);
});
for(const n of['pointerup','pointercancel','pointerleave'])$('#kill').addEventListener(n,()=>{clearTimeout(killTimer);$('#kill').className=''});
addEventListener('contextmenu',e=>e.preventDefault());
addEventListener('blur',letGoAll);
addEventListener('pagehide',hangUp);
addEventListener('pageshow',connect);
document.addEventListener('visibilitychange',()=>document.hidden?hangUp():connect());
setInterval(()=>{
  if(ws&&ws.readyState<2&&now()-heard>1500&&ready){const s=ws;ws=null;ready=false;letGoAll();s.close();show('Not connected');connect()}
  else send();
},50);
connect();
</script></body></html>
)PAGE";
