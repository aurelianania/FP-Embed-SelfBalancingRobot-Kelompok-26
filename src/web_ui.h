#pragma once
#include <pgmspace.h>

const char PAGE[] PROGMEM = R"rawliteral(<!doctype html><html lang="id"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no"><title>BalanceBot BBT8 WiFi</title>
<style>
*{box-sizing:border-box;-webkit-touch-callout:none;-webkit-user-select:none;user-select:none}
body{margin:0;background:#0e1620;color:#eef4ff;font:14px system-ui,sans-serif;overscroll-behavior:none}
.topbar{display:flex;align-items:center;justify-content:space-between;gap:8px;padding:8px 14px;background:#162231;border-bottom:1px solid #293c54;flex-wrap:wrap}
.topbar h1{margin:0;font-size:15px}
#status{font-size:13px;color:#9fd3ff;font-weight:600}
.pad{display:grid;grid-template-columns:145px 1fr 210px;gap:12px;padding:12px;max-width:1020px;margin:0 auto;align-items:stretch}
@media(max-width:680px){.pad{grid-template-columns:108px 1fr 154px;gap:8px;padding:8px}}
.card{background:#182536;border:1px solid #2a3e57;border-radius:14px;padding:10px;display:flex;flex-direction:column;justify-content:center}
.drive-col{display:flex;flex-direction:column;gap:10px;height:100%}
.turn-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;height:100%}
.joy{flex:1;min-height:78px;font-size:17px;font-weight:700;border-radius:14px;border:2px solid #4d739e;background:#233d5c;color:#fff;touch-action:none;cursor:pointer;display:flex;align-items:center;justify-content:center;text-align:center}
.joy.on,.joy:active{background:#2d78c2;border-color:#7ec4ff}
.actions{display:flex;gap:6px;flex-wrap:wrap;justify-content:center;margin-bottom:8px}
button,input{font:inherit;padding:7px 10px;border-radius:9px;border:1px solid #5a708a}
button{background:#284466;color:#fff;touch-action:none;cursor:pointer;font-size:13px}
button:active{background:#3e6999}
#arm{background:#1d6b43;border-color:#34a068}#stop{background:#9f2636;border-color:#cf4254}#save{background:#1f5e7a;border-color:#38a1d1}#calib{background:#7d5318;border-color:#c2852d}
.slider-box{margin-top:4px}
.slider-box label{font-size:12px;color:#b4cbe4;display:flex;flex-direction:column;gap:2px}
input[type=range]{padding:0;width:100%;accent-color:#38bdf8}
.tel{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:5px;font-family:ui-monospace,monospace;font-size:12px;margin-top:8px}
.tel div{background:#0e1620;padding:5px 6px;border-radius:7px}
.tel span{display:block;font-size:10px;color:#8aa2bf}
details{max-width:1020px;margin:0 auto 14px;padding:0 12px}
summary{background:#182536;border:1px solid #2a3e57;border-radius:10px;padding:9px 12px;cursor:pointer;font-weight:600}
.adv{background:#182536;border:1px solid #2a3e57;border-radius:12px;padding:12px;margin-top:8px;display:grid;grid-template-columns:1.15fr 0.85fr;gap:12px}
@media(max-width:740px){.adv{grid-template-columns:1fr}}
.fgrid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:6px}
@media(max-width:520px){.fgrid{grid-template-columns:repeat(3,minmax(0,1fr))}}
.fgrid label{font-size:11px;color:#b4cbe4;display:flex;flex-direction:column;gap:2px}
.fgrid input,.cli input{width:100%;background:#0e1620;color:#eef4ff;padding:6px;-webkit-user-select:text;user-select:text}
.cli{display:flex;gap:6px;margin-top:8px}
.cli input{flex:1}
.btnrow{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}
pre{background:#0e1620;padding:8px;border-radius:8px;font-size:11px;max-height:170px;overflow:auto;margin:6px 0 0;white-space:pre;font-family:ui-monospace,monospace;-webkit-user-select:text;user-select:text}
</style>
<div class="topbar">
  <h1>Self-Balancing Robot — BalanceBot (BBT8 WiFi)</h1>
  <span id="status" role="status">Menghubungkan…</span>
</div>
<div class="pad">
  <div class="card">
    <div class="drive-col">
      <button class="joy" data-axis="d" data-val="1">↑<br>Maju</button>
      <button class="joy" data-axis="d" data-val="-1">↓<br>Mundur</button>
    </div>
  </div>
  <div class="card">
    <div class="actions">
      <button id="arm">Aktifkan</button>
      <button id="stop">Matikan Motor</button>
      <button id="zero">Set Zero</button>
      <button id="calib">Kalibrasi Gyro</button>
      <button id="save">Simpan NVS</button>
    </div>
    <div class="slider-box">
      <label><span>Kecepatan: <b id="v_spd">80</b>% (aman maks 100%)</span><input id="r_spd" type="range" min="30" max="100" step="5" value="80"></label>
    </div>
    <div class="tel">
      <div><span>Sudut / Tgt</span><b id="t_ang">-</b></div>
      <div><span>Gyro / Yaw</span><b id="t_gy">-</b></div>
      <div><span>vhat / vLpf</span><b id="t_vh">-</b></div>
      <div><span>Out / V</span><b id="t_out">-</b></div>
      <div><span>PWM L / R</span><b id="t_pwm">-</b></div>
      <div><span>Trim / spdE</span><b id="t_trm">-</b></div>
      <div><span>Gerak (d/t)</span><b id="t_mv">0 / 0</b></div>
      <div><span>dtMax / Up</span><b id="t_up">-</b></div>
    </div>
    <output id="message" style="font-size:12px;color:#7de0a8;margin-top:6px;text-align:center"></output>
  </div>
  <div class="card">
    <div class="turn-row">
      <button class="joy" data-axis="t" data-val="-1">↶<br>Kiri</button>
      <button class="joy" data-axis="t" data-val="1">↷<br>Kanan</button>
    </div>
  </div>
</div>
<details>
  <summary>Tuning Parameter BBT8 &amp; Log 50 Hz</summary>
  <div class="adv">
    <div>
      <form id="pid">
        <div class="fgrid">
          <label>Kp<input required type="number" step="any"></label>
          <label>Ki<input required type="number" step="any"></label>
          <label>Kd<input required type="number" step="any"></label>
          <label>Kv (cepat)<input required type="number" step="any"></label>
          <label>kvDrive<input required type="number" step="any"></label>
          <label>Setpoint (°)<input required type="number" step="any"></label>
          <label>maxLean (°)<input required type="number" step="any"></label>
          <label>maxTurn<input required type="number" step="any"></label>
          <label>dzL<input required type="number" step="1"></label>
          <label>dzR<input required type="number" step="1"></label>
          <label>yawKp<input required type="number" step="any"></label>
        </div>
        <div class="btnrow">
          <button type="submit">Terapkan Live</button>
          <button type="button" id="reload">Muat Ulang</button>
          <button type="button" id="defbtn">Default BBT8</button>
        </div>
      </form>
      <form id="cliform" class="cli">
        <input id="cli_in" type="text" placeholder="Perintah cepat (mis: s -0.60, y -0.8, ml 125)">
        <button type="submit">Kirim</button>
      </form>
    </div>
    <div>
      <div class="btnrow" style="margin-top:0">
        <button type="button" id="fetch50">Tarik Buffer 50 Hz</button>
        <button type="button" id="clr50">Clear Buffer</button>
        <button type="button" id="copy">Salin Log</button>
      </div>
      <pre id="log">Klik "Tarik Buffer 50 Hz" untuk mengambil 5 detik terakhir (250 sampel @ 50 Hz).</pre>
    </div>
  </div>
</details>
<script>
const $=id=>document.getElementById(id), fields=[...$('pid').querySelectorAll('input')];
let enabled=false,busy=false,spdInit=false,fieldsInit=false,lastCsv='';
const ptrs=new Map(), keys=new Set();
function msg(t,err){const m=$('message');m.textContent=t;m.style.color=err?'#ff98a4':'#7de0a8';}
function getMove(){
  let d=0,t=0;
  for(const v of ptrs.values()){if(v.a==='d')d=v.v;if(v.a==='t')t=v.v;}
  if(keys.has('KeyW')||keys.has('ArrowUp'))d=1;
  if(keys.has('KeyS')||keys.has('ArrowDown'))d=-1;
  if(keys.has('KeyA')||keys.has('ArrowLeft'))t=-1;
  if(keys.has('KeyD')||keys.has('ArrowRight'))t=1;
  return [d,t];
}
function syncBtnUI(){
  const [d,t]=getMove();
  $('t_mv').textContent=`${d} / ${t}`;
  document.querySelectorAll('.joy').forEach(b=>{
    const on=(b.dataset.axis==='d'&&+b.dataset.val===d)||(b.dataset.axis==='t'&&+b.dataset.val===t);
    b.classList.toggle('on',on);
  });
}
async function send(cmd){
  const ac=new AbortController(),tm=setTimeout(()=>ac.abort(),900);
  try{
    const r=await fetch('/command',{method:'POST',headers:{'X-Robot':'1','Content-Type':'text/plain'},body:cmd,signal:ac.signal});
    const txt=await r.text();
    if(!r.ok)throw Error(txt||('HTTP '+r.status));
    return txt;
  }finally{clearTimeout(tm);}
}
function releaseMove(){ptrs.clear();keys.clear();syncBtnUI();}
$('stop').onclick=()=>{enabled=false;releaseMove();send('stop').then(t=>msg(t)).catch(e=>msg(e.message,1));};
$('arm').onclick=()=>send('arm').then(t=>{enabled=true;msg(t);}).catch(e=>msg(e.message,1));
$('zero').onclick=()=>send('zero').then(t=>{fieldsInit=false;msg(t);}).catch(e=>msg(e.message,1));
$('calib').onclick=()=>send('calib').then(t=>msg(t)).catch(e=>msg(e.message,1));
$('save').onclick=()=>send('save').then(t=>msg(t)).catch(e=>msg(e.message,1));
$('reload').onclick=()=>{fieldsInit=false;msg('Memuat parameter dari ESP32...');};
$('defbtn').onclick=()=>send('default').then(t=>{fieldsInit=false;msg(t);}).catch(e=>msg(e.message,1));
$('r_spd').oninput=()=>{const v=$('r_spd').value;$('v_spd').textContent=v;send(`speed ${v}`).catch(()=>{});};
$('pid').onsubmit=async e=>{
  e.preventDefault();
  try{const t=await send('tune '+fields.map(x=>x.value).join(' '));msg(t);}
  catch(er){msg(er.message,1);}
};
$('cliform').onsubmit=async e=>{
  e.preventDefault();
  const v=$('cli_in').value.trim();if(!v)return;
  try{const t=await send(v);msg(t);$('cli_in').value='';fieldsInit=false;}
  catch(er){msg(er.message,1);}
};
$('fetch50').onclick=async()=>{
  try{
    const r=await fetch('/tel',{cache:'no-store'});
    lastCsv=await r.text();
    const lines=lastCsv.trim().split('\n');
    $('log').textContent=lines.slice(-40).join('\n');
    msg(`Buffer ditarik: ${Math.max(0,lines.length-1)} sampel @ 50 Hz.`);
  }catch(e){msg('Gagal tarik buffer: '+e.message,1);}
};
$('clr50').onclick=async()=>{
  try{await fetch('/tel?clear=1',{cache:'no-store'});lastCsv='';$('log').textContent='Buffer dibersihkan.';msg('Buffer 50 Hz dikosongkan.');}
  catch(e){msg(e.message,1);}
};
$('copy').onclick=async()=>{
  if(!lastCsv){msg('Tarik buffer dulu.',1);return;}
  try{await navigator.clipboard.writeText(lastCsv);msg('CSV 50 Hz disalin.');}
  catch{msg('Blok teks log secara manual.',1);}
};
let sentIdle=true;
setInterval(async()=>{
  if(!enabled||busy)return;
  const [d,t]=getMove();
  if(d===0&&t===0&&sentIdle)return;
  busy=true;
  try{await send(`move ${d} ${t}`);sentIdle=(d===0&&t===0);}catch{}
  finally{busy=false;}
},100);
for(const b of document.querySelectorAll('.joy')){
  b.addEventListener('pointerdown',e=>{
    e.preventDefault();
    try{b.setPointerCapture(e.pointerId);}catch{}
    ptrs.set(e.pointerId,{a:b.dataset.axis,v:+b.dataset.val});
    syncBtnUI();
  });
  const rel=e=>{ptrs.delete(e.pointerId);syncBtnUI();};
  b.addEventListener('pointerup',rel);
  b.addEventListener('pointercancel',rel);
  b.addEventListener('lostpointercapture',rel);
  b.addEventListener('contextmenu',e=>e.preventDefault());
}
window.addEventListener('keydown',e=>{
  if(document.activeElement&&document.activeElement.tagName==='INPUT')return;
  if(['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.code)){keys.add(e.code);syncBtnUI();}
});
window.addEventListener('keyup',e=>{keys.delete(e.code);syncBtnUI();});
window.addEventListener('blur',releaseMove);
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseMove();});
async function poll(){
  const ac=new AbortController(),tm=setTimeout(()=>ac.abort(),900);
  try{
    const s=await(await fetch('/status',{cache:'no-store',signal:ac.signal})).json();
    enabled=!!s.en;
    const stTxt=s.st===1?'BALANCE AKTIF':(s.st===0?'JATUH / TEGAKKAN':'MOTOR OFF');
    $('status').textContent=`${s.ang.toFixed(2)}° · ${stTxt}`;
    $('t_ang').textContent=`${s.ang.toFixed(1)} / ${s.tgt.toFixed(2)}°`;
    $('t_gy').textContent=`${s.rate.toFixed(0)} / ${s.yaw.toFixed(0)}`;
    $('t_vh').textContent=`${s.vhat.toFixed(2)} / ${s.vLpf.toFixed(2)}`;
    $('t_out').textContent=`${s.out.toFixed(0)} / ${s.V.toFixed(0)}`;
    $('t_pwm').textContent=`${s.pwmL} / ${s.pwmR}`;
    $('t_trm').textContent=`${s.trim.toFixed(2)} / ${s.spdEst.toFixed(0)}`;
    $('t_up').textContent=`${s.dtMax}us · ${s.up}s`;
    if(!fieldsInit){
      fieldsInit=true;
      const vals=[s.kp,s.ki,s.kd,s.kv,s.kvDrive,s.set,s.maxLean,s.maxTurn,s.dzL,s.dzR,s.yawKp];
      fields.forEach((x,i)=>x.value=vals[i]);
    }
    if(!spdInit&&s.spd){spdInit=true;$('r_spd').value=s.spd;$('v_spd').textContent=s.spd;}
  }catch{$('status').textContent='Wi-Fi jeda (robot tetap balance)';}
  finally{clearTimeout(tm);setTimeout(poll,200);}
}
poll();
</script></html>)rawliteral";
