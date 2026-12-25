#pragma once
#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ramu Stage-1 Nav &amp; Telemetry</title>
<style>
body{font-family:system-ui,sans-serif;background:#0f172a;color:#f1f5f9;margin:0;padding:12px;text-align:center}
h2{margin:0 0 4px;font-size:20px} .sub{color:#94a3b8;font-size:12px;margin-bottom:10px}
.wrap{max-width:480px;margin:0 auto}
.cambox{background:#020617;border:1px solid #334155;border-radius:10px;overflow:hidden;margin-bottom:10px;position:relative}
.cambox img{width:100%;display:block;max-height:270px;object-fit:contain;background:#000}
.cambar{display:flex;justify-content:space-between;align-items:center;padding:6px 10px;background:#1e293b;font-family:monospace;font-size:12px;color:#cbd5e1}
.card{background:#1e293b;border-radius:10px;padding:10px 12px;margin:8px 0;font-family:monospace;font-size:13px;text-align:left}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:8px 0}
button{padding:14px 8px;border:none;border-radius:10px;font-size:15px;font-weight:700;cursor:pointer;color:#fff;background:#059669}
button:active{transform:scale(0.97)}
.stop{background:#dc2626;width:100%;padding:14px;font-size:17px;margin:8px 0;display:block}
.util{background:#475569;padding:6px 10px;font-size:12px;border-radius:7px}
</style></head><body>
<div class="wrap">
<h2>🤖 Ramu Stage-1 FPV + PID Control</h2>
<div class="sub">Closed-loop 50 Hz PID · Live Camera + ArUco · Keys: W/A/S/D, Q/E, Space=STOP</div>
<div class="cambox">
  <img id="cam" src="http://192.168.1.21:8080/preview.mjpg" alt="Camera waiting... Start Camera on phone">
  <div class="cambar">
    <span id="camst">Cam: connecting...</span>
    <button class="util" onclick="reloadCam()">↻ Reload Cam</button>
  </div>
</div>
<button class="stop" onclick="go(0,0,0)">🛑 EMERGENCY STOP (Space)</button>
<div class="grid">
  <button onclick="go(0,0,0.8)">↺ CCW (Q)</button>
  <button onclick="go(s(),0,0)">⬆ FWD (W)</button>
  <button onclick="go(0,0,-0.8)">↻ CW (E)</button>
  <button onclick="go(0,s(),0)">⬅ LEFT (A)</button>
  <button onclick="go(-s(),0,0)">⬇ BACK (S)</button>
  <button onclick="go(0,-s(),0)">➡ RIGHT (D)</button>
</div>
<div class="card">
  <div>Status: <b id="st">IDLE</b> &nbsp;|&nbsp; IMU: <b id="im">-</b></div>
  <div>Odom: x=<b id="ox">0.00</b>m &nbsp; y=<b id="oy">0.00</b>m &nbsp; yaw=<b id="oth">0.0</b>°</div>
  <div>Vel:  vx=<b id="vx">0.00</b> &nbsp; vy=<b id="vy">0.00</b> &nbsp; wz=<b id="wz">0.00</b></div>
  <div>Enc:  M1=<b id="e1">0</b> &nbsp; M2=<b id="e2">0</b> &nbsp; M3=<b id="e3">0</b></div>
  <div style="margin-top:8px;display:flex;gap:8px;align-items:center;flex-wrap:wrap">
    Speed: <input id="spd" type="range" min="10" max="40" value="22" oninput="document.getElementById('sv').textContent=(this.value/100).toFixed(2)">
    <b id="sv">0.22</b> m/s
    <button class="util" onclick="fetch('/zero')">Zero Odom</button>
    <button id="gbtn" class="util" onclick="toggleGuard()">Guard: OFF</button>
  </div>
</div>
<div class="card">
  <div style="font-weight:700;margin-bottom:4px;color:#38bdf8">📡 Live Safety Sensors (6× VL53L0X + HC-SR04 + Bumper)</div>
  <div>Front: FL=<b id="t0">-</b> &nbsp; US=<b id="us">-</b> &nbsp; FR=<b id="t1">-</b></div>
  <div>Sides: SL=<b id="t2">-</b> &nbsp; SR=<b id="t3">-</b></div>
  <div>Cliff: CL=<b id="t4">-</b> &nbsp; CR=<b id="t5">-</b> &nbsp;|&nbsp; Bumper: <b id="bmp">-</b></div>
</div>
</div>
<script>
const CAM_HOST = 'http://192.168.1.21:8080';
let guardOn = false;
function s(){ return document.getElementById('spd').value / 100.0; }
function reloadCam(){ document.getElementById('cam').src = CAM_HOST + '/preview.mjpg?t=' + Date.now(); }
async function go(vx,vy,wz){ await fetch(`/vel?vx=${vx}&vy=${vy}&wz=${wz}`); poll(); }
async function toggleGuard(){ guardOn = !guardOn; await fetch('/guard?en='+(guardOn?1:0)); poll(); }
function fmtMm(v){ return v < 0 ? 'OFF' : v + 'mm'; }
async function poll(){
  try{
    const j = await (await fetch('/status')).json();
    document.getElementById('st').textContent = j.status;
    document.getElementById('im').textContent = j.imu ? 'OK ('+j.yaw.toFixed(1)+'°)' : 'OFF';
    document.getElementById('ox').textContent = j.x.toFixed(2);
    document.getElementById('oy').textContent = j.y.toFixed(2);
    document.getElementById('oth').textContent = (j.th*57.2958).toFixed(1);
    document.getElementById('vx').textContent = j.vx.toFixed(2);
    document.getElementById('vy').textContent = j.vy.toFixed(2);
    document.getElementById('wz').textContent = j.wz.toFixed(2);
    document.getElementById('e1').textContent = j.m1;
    document.getElementById('e2').textContent = j.m2;
    document.getElementById('e3').textContent = j.m3;
    for(let i=0;i<6;i++){ document.getElementById('t'+i).textContent = fmtMm(j.tof[i]); }
    document.getElementById('us').textContent = j.us < 0 ? '---' : j.us.toFixed(1)+'cm';
    const bEl = document.getElementById('bmp');
    bEl.textContent = j.bmp ? '🛑 HIT!' : 'OK';
    bEl.style.color = j.bmp ? '#f87171' : '#34d399';
    guardOn = !!j.guard;
    const gb = document.getElementById('gbtn');
    gb.textContent = 'Guard: ' + (guardOn ? 'ON' : 'OFF');
    gb.style.background = guardOn ? '#059669' : '#475569';
  }catch(e){}
}
async function pollCam(){
  try{
    const c = await (await fetch(CAM_HOST + '/status')).json();
    const d = c.dock;
    document.getElementById('camst').textContent = d
      ? `ArUco ID0: ${(d.dist_m*100).toFixed(0)}cm X:${(d.x_m*100).toFixed(0)}cm Yaw:${d.yaw_deg.toFixed(0)}° (${c.fps}fps)`
      : `Cam: ${c.fps} FPS · No ArUco`;
  }catch(e){ document.getElementById('camst').textContent = 'Cam offline'; }
}
document.addEventListener('keydown', (e)=>{
  if(e.repeat) return;
  const k = e.key.toLowerCase();
  if(k==='w') go(s(),0,0);
  else if(k==='s') go(-s(),0,0);
  else if(k==='a') go(0,s(),0);
  else if(k==='d') go(0,-s(),0);
  else if(k==='q') go(0,0,0.8);
  else if(k==='e') go(0,0,-0.8);
  else if(k===' ') { e.preventDefault(); go(0,0,0); }
});
setInterval(poll, 250); setInterval(pollCam, 600); poll(); pollCam();
</script></body></html>
)rawliteral";
