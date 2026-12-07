#pragma once

namespace rc
{

inline constexpr const char* DASHBOARD_HTML = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Robot Cleaner V2 — Mission Control & Live SLAM</title>
<style>
  :root {
    --bg: #0d1117;
    --panel: #161b22;
    --border: #30363d;
    --text: #e6edf3;
    --muted: #8b949e;
    --accent: #2f81f7;
    --green: #238636;
    --green-bright: #3fb950;
    --red: #da3633;
    --amber: #d29922;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', system-ui, sans-serif; }
  body { background: var(--bg); color: var(--text); height: 100vh; display: grid; grid-template-columns: 360px 1fr 340px; overflow: hidden; }
  .sidebar { background: var(--panel); border-right: 1px solid var(--border); padding: 14px; overflow-y: auto; display: flex; flex-direction: column; gap: 12px; }
  .sidebar.right { border-right: none; border-left: 1px solid var(--border); }
  .card { background: #0d1117; border: 1px solid var(--border); border-radius: 10px; padding: 12px; display: flex; flex-direction: column; gap: 8px; }
  h2 { font-size: 15px; font-weight: 700; display: flex; align-items: center; justify-content: space-between; }
  h3 { font-size: 12px; text-transform: uppercase; letter-spacing: 0.6px; color: var(--muted); }
  .row { display: flex; gap: 6px; align-items: center; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  button { background: #21262d; color: var(--text); border: 1px solid var(--border); border-radius: 7px; padding: 8px 10px; font-size: 13px; font-weight: 600; cursor: pointer; transition: 0.12s; }
  button:hover { background: #30363d; }
  button.primary { background: var(--green); border-color: var(--green-bright); color: #fff; }
  button.primary:hover { background: #2ea043; }
  button.danger { background: var(--red); border-color: #f85149; color: #fff; font-size: 14px; padding: 10px; }
  button.danger:hover { background: #f85149; }
  button.active-tab { background: var(--accent); border-color: #58a6ff; color: #fff; }
  input[type="text"], select { background: #161b22; color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 8px; font-size: 13px; width: 100%; }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  .badge { padding: 2px 8px; border-radius: 99px; font-size: 11px; font-weight: 700; }
  .badge.ok { background: rgba(63,185,80,0.18); color: var(--green-bright); border: 1px solid rgba(63,185,80,0.4); }
  .badge.warn { background: rgba(210,153,34,0.18); color: #e3b341; border: 1px solid rgba(210,153,34,0.4); }
  .badge.err { background: rgba(248,81,73,0.18); color: #ff7b72; border: 1px solid rgba(248,81,73,0.4); }
  .stat-line { display: flex; justify-content: space-between; font-size: 12.5px; color: var(--muted); }
  .stat-line b { color: var(--text); font-variant-numeric: tabular-nums; }
  .progress-wrap { height: 10px; background: #21262d; border-radius: 99px; overflow: hidden; border: 1px solid var(--border); }
  .progress-bar { height: 100%; background: linear-gradient(90deg, #238636, #3fb950); width: 0%; transition: width 0.2s; }
  .center-pane { position: relative; display: flex; flex-direction: column; background: #090d12; }
  .topbar { padding: 9px 14px; background: var(--panel); border-bottom: 1px solid var(--border); display: flex; align-items: center; justify-content: space-between; gap: 12px; font-size: 13px; }
  #mapCanvas { flex: 1; width: 100%; height: 100%; cursor: crosshair; display: block; }
  .legend { position: absolute; bottom: 12px; left: 12px; background: rgba(22,27,34,0.92); border: 1px solid var(--border); border-radius: 8px; padding: 8px 12px; font-size: 11.5px; display: flex; flex-wrap: wrap; gap: 12px; pointer-events: none; }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; vertical-align: middle; }
  .wheel-box { background: #161b22; border: 1px solid var(--border); border-radius: 6px; padding: 6px; font-size: 11.5px; }
  .wasd-pad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 5px; text-align: center; }
  code { font-family: Consolas, monospace; font-size: 11px; color: #79c0ff; background: #161b22; padding: 2px 4px; border-radius: 4px; }
</style>
</head>
<body>

<!-- LEFT PANEL: CONTROLS & MISSION -->
<div class="sidebar">
  <h2>Robot Cleaner V2 <span id="connBadge" class="badge ok">SIMULATOR</span></h2>

  <div class="card">
    <h3>1. Target Source: Simulator or Real Robot</h3>
    <div class="grid2">
      <button id="btnSim" class="active-tab" onclick="setSource('sim')">Room Simulator</button>
      <button id="btnReal" onclick="setSource('real')">Real ESP32</button>
    </div>
    <div id="realIpRow" class="row" style="display:none; margin-top:4px;">
      <input type="text" id="espIp" placeholder="Auto-discover (e.g. 192.168.137.58)">
      <button onclick="setSource('real')">Connect</button>
    </div>
    <div class="stat-line"><span>Link / Latency:</span><b id="pingTxt">Internal 60 Hz</b></div>
    <div class="stat-line"><span>RPLIDAR C1 Rate:</span><b id="lidarHzTxt">10.0 Hz</b></div>
  </div>

  <button class="danger" onclick="sendCtrl({cmd:'stop'})">EMERGENCY STOP (Space)</button>

  <div class="card">
    <h3>2. Autonomous Cleaning Mission</h3>
    <div class="stat-line"><span>Mission Stage:</span><b id="stageTxt" style="color:#58a6ff;">Idle (Stopped)</b></div>
    <div class="stat-line"><span>Camera Room Coverage:</span><b id="covTxt">0.0%</b></div>
    <div class="progress-wrap"><div class="progress-bar" id="covBar"></div></div>
    <div class="stat-line"><span>Papers Delivered to Base:</span><b id="pickedTxt">0 / 0</b></div>
    <button class="primary" onclick="sendCtrl({cmd:'start_mission'})">START: Room Sweep + Paper Pickup</button>
    <div class="grid2">
      <button onclick="sendCtrl({cmd:'return_base'})">Return to Base (0,0)</button>
      <button onclick="sendCtrl({cmd:'reset_map'})">Reset SLAM Map</button>
    </div>
  </div>

  <div class="card">
    <h3>3. Map Left-Click Action</h3>
    <div class="grid2">
      <button id="clickDriveBtn" class="active-tab" onclick="setClickMode('goto')">Drive to Point</button>
      <button id="clickPaperBtn" onclick="setClickMode('paper')">Drop Virtual Paper</button>
    </div>
    <div style="font-size:11.5px; color:var(--muted);">Tip: click anywhere on the 2D map to send the robot there or place a crumpled paper target! Scroll wheel zooms, drag pans.</div>
  </div>

  <div class="card">
    <h3>4. Manual Mecanum Drive (WASD + Q/E)</h3>
    <div class="wasd-pad">
      <button onmousedown="holdDrive(0,0,1)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(0,0,1);return false;" ontouchend="releaseDrive()">Q ↺</button>
      <button onmousedown="holdDrive(1,0,0)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(1,0,0);return false;" ontouchend="releaseDrive()">W ↑</button>
      <button onmousedown="holdDrive(0,0,-1)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(0,0,-1);return false;" ontouchend="releaseDrive()">E ↻</button>
      <button onmousedown="holdDrive(0,1,0)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(0,1,0);return false;" ontouchend="releaseDrive()">A ←</button>
      <button onmousedown="holdDrive(-1,0,0)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(-1,0,0);return false;" ontouchend="releaseDrive()">S ↓</button>
      <button onmousedown="holdDrive(0,-1,0)" onmouseup="releaseDrive()" onmouseleave="if(holdTimer)releaseDrive()" ontouchstart="holdDrive(0,-1,0);return false;" ontouchend="releaseDrive()">D →</button>
    </div>
  </div>
</div>

<!-- CENTER PANE: INTERACTIVE 2D SLAM & COVERAGE CANVAS -->
<div class="center-pane">
  <div class="topbar">
    <div>Pose: <b id="poseTxt">X=0 mm, Y=0 mm, Yaw=0.0°</b> | Cursor: <span id="mouseWorldTxt">(0, 0) mm</span></div>
    <div class="row">
      <label style="font-size:12px; display:flex; align-items:center; gap:4px; cursor:pointer;">
        <input type="checkbox" id="chkRays" checked> LiDAR Rays
      </label>
      <label style="font-size:12px; display:flex; align-items:center; gap:4px; cursor:pointer; margin-left:8px;">
        <input type="checkbox" id="chkUsCones" checked> Ultrasonic Cones
      </label>
      <label style="font-size:12px; display:flex; align-items:center; gap:4px; cursor:pointer; margin-left:8px;">
        <input type="checkbox" id="chkCov" checked> Camera Coverage
      </label>
      <button style="padding:4px 8px; margin-left:8px;" onclick="resetView()">Center View</button>
    </div>
  </div>
  <canvas id="mapCanvas"></canvas>
  <div class="legend">
    <span><i class="dot" style="background:#e6edf3"></i>Wall / Tall Obstacle (#)</span>
    <span><i class="dot" style="background:#ff6b35"></i>Ultrasonic obstacle (glass or low object)</span>
    <span><i class="dot" style="background:#1c2530"></i>Free Floor (.)</span>
    <span><i class="dot" style="background:#1f5733"></i>Camera Inspected</span>
    <span><i class="dot" style="background:#f0883e"></i>Paper Ball</span>
    <span><i class="dot" style="background:#3fb950"></i>Home Base (0,0)</span>
    <span><i class="dot" style="background:#58a6ff"></i>Theta* Path</span>
  </div>
</div>

<!-- RIGHT PANEL: SPEED, PID, SENSORS & TEAMMATE API -->
<div class="sidebar right">
  <div class="card">
    <h3>Speed, Drive Mode & Geometry</h3>
    <div class="stat-line"><span>Cruise Speed (PWM):</span><b id="spdVal">100</b></div>
    <input type="range" id="spdRange" min="60" max="185" value="100" oninput="pushTuning()">

    <div class="stat-line"><span>Turn Speed (PWM):</span><b id="turnVal">95</b></div>
    <input type="range" id="turnRange" min="65" max="165" value="95" oninput="pushTuning()">

    <div class="stat-line"><span>Wheel Control Mode:</span></div>
    <select id="pidSelect" onchange="pushTuning()">
      <option value="0" selected>Smooth Direct PWM (Battery Safe — Recommended)</option>
      <option value="1">Smart ESP32 PID (Requires Working Encoders)</option>
      <option value="2">Motion 2350 Pro Hardware PID</option>
    </select>

    <div class="stat-line" style="margin-top:4px;"><span>LiDAR 0° Offset (deg):</span><b id="lidOffVal">0°</b></div>
    <input type="range" id="lidOffRange" min="-180" max="180" step="90" value="0" oninput="pushTuning()">

    <div class="grid2" style="margin-top:4px;">
      <button onclick="sendCtrl({cmd:'wheel_diag'})">Test Wheels M1–M4</button>
      <button onclick="sendCtrl({cmd:'beep'})">Test Buzzer</button>
    </div>
  </div>

  <div class="card">
    <h3>Wheels M1–M4 & Range Sensors</h3>
    <div class="grid2">
      <div class="wheel-box">M1 (FL): <b id="w0">0</b> RPM<br><span style="color:var(--muted)" id="p0">PWM: 0</span></div>
      <div class="wheel-box">M2 (FR): <b id="w1">0</b> RPM<br><span style="color:var(--muted)" id="p1">PWM: 0</span></div>
      <div class="wheel-box">M3 (RL): <b id="w2">0</b> RPM<br><span style="color:var(--muted)" id="p2">PWM: 0</span></div>
      <div class="wheel-box">M4 (RR): <b id="w3">0</b> RPM<br><span style="color:var(--muted)" id="p3">PWM: 0</span></div>
    </div>
    <div class="stat-line"><span>Ultrasonic (F / L / R):</span><b id="usTxt">&gt;200 cm / &gt;200 cm / &gt;200 cm</b></div>
    <div class="stat-line"><span>Clearance (F / B / L / R):</span><b id="secTxt">--</b></div>
    <div class="stat-line"><span>Safety Guard:</span><b id="safeTxt" style="color:var(--green-bright)">Clear</b></div>
  </div>

  <div class="card">
    <h3>Camera Align &amp; 4-DOF Arm</h3>
    <button class="primary" onclick="sendCtrl({cmd:'visual_pick_test'})">TEST: Visual Align &amp; Pick (y=0 -&gt; x -&gt; Grab)</button>
    <div class="stat-line"><span>Live Camera Paper:</span><b id="liveCamTxt" style="color:var(--muted)">None</b></div>
    <div class="stat-line"><span>Align Status:</span><b id="alignStatTxt">Idle</b></div>
    <div class="stat-line"><span>Vision Latency:</span><b id="visionLatTxt">-</b></div>
    <div class="stat-line"><span>Arm HW Status:</span><b id="armHwTxt">IDLE</b></div>

    <label style="font-size:12.5px; display:flex; align-items:center; gap:6px; cursor:pointer; margin-top:2px;">
      <input type="checkbox" id="chkAutoArm" checked onchange="pushTuning()">
      Auto-simulate arm (OFF automatically in Real Robot mode)
    </label>
    <div class="stat-line"><span>Pick Distance (from US):</span><b id="pickDistVal">14.0 cm</b></div>
    <input type="range" id="pickDistRange" min="8.0" max="19.0" step="0.5" value="14.0" oninput="pushTuning()">
    <div class="stat-line"><span>Camera Max Range:</span><b id="camDistVal">1150 mm</b></div>
    <input type="range" id="camDistRange" min="500" max="2200" step="50" value="1150" oninput="pushTuning()">

    <div class="stat-line"><span>Active Arm Task:</span><b id="armTaskTxt">NONE</b></div>
    <div class="grid2">
      <button onclick="sendArmDirect('pick')">Arm: Pick Now</button>
      <button onclick="sendArmDirect('drop')">Arm: Drop</button>
      <button onclick="sendArmDirect('open')">Grip: Open (90)</button>
      <button onclick="sendArmDirect('close')">Grip: Close (30)</button>
      <button onclick="sendArmDirect('park')">Arm: Park</button>
      <button onclick="sendArmDirect('ready')">Arm: Ready</button>
    </div>
    <div class="grid2" style="margin-top:2px;">
      <button onclick="manualArmResult(true)">Sim: Grabbed OK</button>
      <button onclick="manualArmResult(false)">Sim: Missed</button>
    </div>
    <div style="font-size:11px; color:var(--muted); line-height:1.45; margin-top:2px;">
      <b>Camera &amp; Arm API:</b><br>
      - Vision: <code>POST /api/vision/paper</code><br>
      - Arm: <code>GET /api/arm/task</code> &amp; <code>POST /api/arm/result</code>
    </div>
  </div>
</div>

<script>
let state = null;
let clickMode = 'goto';
let camZoom = 0.14; // px per mm
let camCenterX = 1200; // mm
let camCenterY = 0;    // mm
let isDragging = false, dragStartX = 0, dragStartY = 0;

const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');

function resizeCanvas() {
  canvas.width = canvas.clientWidth;
  canvas.height = canvas.clientHeight;
}
window.addEventListener('resize', resizeCanvas);
resizeCanvas();

function resetView() {
  camZoom = 0.15;
  camCenterX = state ? state.pose.x : 1000;
  camCenterY = state ? state.pose.y : 0;
}

function worldToScreen(wx, wy) {
  return [
    canvas.width * 0.5 + (wx - camCenterX) * camZoom,
    canvas.height * 0.5 - (wy - camCenterY) * camZoom
  ];
}
function screenToWorld(sx, sy) {
  return [
    camCenterX + (sx - canvas.width * 0.5) / camZoom,
    camCenterY - (sy - canvas.height * 0.5) / camZoom
  ];
}

canvas.addEventListener('wheel', e => {
  e.preventDefault();
  const factor = e.deltaY < 0 ? 1.15 : 0.87;
  camZoom = Math.min(0.8, Math.max(0.03, camZoom * factor));
}, {passive: false});

let movedDist = 0;
canvas.addEventListener('mousedown', e => {
  if (e.button === 0 || e.button === 2) {
    isDragging = true;
    dragStartX = e.clientX;
    dragStartY = e.clientY;
    movedDist = 0;
  }
});
window.addEventListener('mousemove', e => {
  const rect = canvas.getBoundingClientRect();
  const [wx, wy] = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
  document.getElementById('mouseWorldTxt').textContent = `(${Math.round(wx)}, ${Math.round(wy)}) mm`;
  if (isDragging) {
    const dx = e.clientX - dragStartX;
    const dy = e.clientY - dragStartY;
    movedDist += Math.hypot(dx, dy);
    if (movedDist > 5) {
      camCenterX -= dx / camZoom;
      camCenterY += dy / camZoom;
      dragStartX = e.clientX;
      dragStartY = e.clientY;
    }
  }
});
window.addEventListener('mouseup', e => {
  if (!isDragging) return;
  isDragging = false;
  if (movedDist <= 5 && e.target === canvas) {
    const rect = canvas.getBoundingClientRect();
    const [wx, wy] = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    if (clickMode === 'goto') {
      sendCtrl({cmd: 'goto', x: Math.round(wx), y: Math.round(wy)});
    } else {
      sendCtrl({cmd: 'add_paper', x: Math.round(wx), y: Math.round(wy)});
    }
  }
});

function setClickMode(m) {
  clickMode = m;
  document.getElementById('clickDriveBtn').classList.toggle('active-tab', m === 'goto');
  document.getElementById('clickPaperBtn').classList.toggle('active-tab', m === 'paper');
}

function setSource(src) {
  document.getElementById('btnSim').classList.toggle('active-tab', src === 'sim');
  document.getElementById('btnReal').classList.toggle('active-tab', src === 'real');
  document.getElementById('realIpRow').style.display = src === 'real' ? 'flex' : 'none';
  if (src === 'sim') {
    sendCtrl({cmd: 'mode_sim'});
  } else {
    sendCtrl({cmd: 'mode_real', ip: document.getElementById('espIp').value.trim()});
  }
}

let driveInFlight = false;
let queuedDrivePayload = null;

async function sendCtrl(payload) {
  if (payload.cmd === 'wasd') {
    if (driveInFlight) {
      queuedDrivePayload = payload;
      return;
    }
    driveInFlight = true;
    try {
      await fetch('/api/control', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(payload)
      });
    } catch (e) {}
    driveInFlight = false;
    if (queuedDrivePayload) {
      const next = queuedDrivePayload;
      queuedDrivePayload = null;
      sendCtrl(next);
    }
    return;
  }
  if (payload.cmd === 'stop') {
    queuedDrivePayload = null;
  }
  try {
    await fetch('/api/control', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload)
    });
  } catch (e) {}
}

function pushTuning() {
  const spd = parseInt(document.getElementById('spdRange').value);
  const trn = parseInt(document.getElementById('turnRange').value);
  const pid = parseInt(document.getElementById('pidSelect').value);
  const loff = parseInt(document.getElementById('lidOffRange').value);
  const autoArm = document.getElementById('chkAutoArm').checked;
  const pickDistCm = parseFloat(document.getElementById('pickDistRange').value);
  const camDist = parseInt(document.getElementById('camDistRange').value);

  document.getElementById('spdVal').textContent = spd;
  document.getElementById('turnVal').textContent = trn;
  document.getElementById('lidOffVal').textContent = loff + ' deg';
  document.getElementById('pickDistVal').textContent = pickDistCm.toFixed(1) + ' cm';
  document.getElementById('camDistVal').textContent = camDist + ' mm';

  sendCtrl({
    cmd: 'tuning',
    cruiseSpeed: spd,
    turnSpeed: trn,
    pidMode: pid,
    lidarOffsetDeg: loff,
    autoSimArm: autoArm,
    visualPickDistCm: pickDistCm,
    camMaxMm: camDist
  });
}

function sendArmDirect(action) {
  const pickDistCm = parseFloat(document.getElementById('pickDistRange').value);
  sendCtrl({cmd: 'arm_direct', action: action, distCm: pickDistCm});
}

async function manualArmResult(ok) {
  const tid = (state && state.armTask) ? state.armTask.taskId : 0;
  await fetch('/api/arm/result', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({task_id: tid, success: ok})
  });
}

// Keyboard WASD + Q/E + Space emergency stop
const keysDown = new Set();
let keyTimer = null;
function computeKeyDrive() {
  let vx = 0, vy = 0, om = 0;
  const spd = parseInt(document.getElementById('spdRange').value);
  const trn = parseInt(document.getElementById('turnRange').value);
  if (keysDown.has('KeyW')) vx += spd;
  if (keysDown.has('KeyS')) vx -= spd;
  if (keysDown.has('KeyA')) vy += spd;
  if (keysDown.has('KeyD')) vy -= spd;
  if (keysDown.has('KeyQ')) om += trn;
  if (keysDown.has('KeyE')) om -= trn;
  sendCtrl({cmd: 'wasd', vx, vy, omega: om});
}
window.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT') return;
  if (e.code === 'Space' || e.code === 'Escape') {
    e.preventDefault();
    keysDown.clear();
    clearInterval(keyTimer);
    keyTimer = null;
    sendCtrl({cmd: 'stop'});
    return;
  }
  if (e.repeat) return;
  if (['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE'].includes(e.code)) {
    keysDown.add(e.code);
    computeKeyDrive();
    if (!keyTimer) keyTimer = setInterval(computeKeyDrive, 100);
  }
});
window.addEventListener('keyup', e => {
  if (['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE'].includes(e.code)) {
    keysDown.delete(e.code);
    if (keysDown.size === 0) {
      clearInterval(keyTimer);
      keyTimer = null;
      sendCtrl({cmd: 'stop'});
    } else {
      computeKeyDrive();
    }
  }
});
window.addEventListener('blur', () => {
  if (keysDown.size > 0 || holdTimer) {
    keysDown.clear();
    clearInterval(keyTimer); keyTimer = null;
    clearInterval(holdTimer); holdTimer = null;
    sendCtrl({cmd: 'stop'});
  }
});

let holdTimer = null;
function holdDrive(fx, fy, fo) {
  const spd = parseInt(document.getElementById('spdRange').value);
  const trn = parseInt(document.getElementById('turnRange').value);
  const send = () => sendCtrl({cmd: 'wasd', vx: fx * spd, vy: fy * spd, omega: fo * trn});
  send();
  clearInterval(holdTimer);
  holdTimer = setInterval(send, 100);
}
function releaseDrive() {
  clearInterval(holdTimer);
  holdTimer = null;
  sendCtrl({cmd: 'stop'});
}

function drawUltrasonicCone(pose, mountFwd, mountLeft, relAngleRad, distMm, stopMm) {
  if (distMm >= 1980) return;
  const cy = Math.cos(pose.yaw), sy = Math.sin(pose.yaw);
  const ox = pose.x + cy * mountFwd - sy * mountLeft;
  const oy = pose.y + sy * mountFwd + cy * mountLeft;
  const ang = pose.yaw + relAngleRad;
  const halfCone = 8.0 * Math.PI / 180.0;

  const [sx, syScreen] = worldToScreen(ox, oy);
  const [ax, ay] = worldToScreen(ox + Math.cos(ang + halfCone) * distMm, oy + Math.sin(ang + halfCone) * distMm);
  const [bx, by] = worldToScreen(ox + Math.cos(ang - halfCone) * distMm, oy + Math.sin(ang - halfCone) * distMm);

  const isStop = distMm <= stopMm;
  const isWarn = distMm <= 650;
  ctx.fillStyle = isStop ? 'rgba(248, 81, 73, 0.28)' : (isWarn ? 'rgba(255, 107, 53, 0.22)' : 'rgba(63, 185, 80, 0.12)');
  ctx.strokeStyle = isStop ? '#ff7b72' : (isWarn ? '#ff6b35' : 'rgba(63, 185, 80, 0.55)');
  ctx.lineWidth = isStop ? 2.2 : 1.5;

  ctx.beginPath();
  ctx.moveTo(sx, syScreen);
  ctx.lineTo(ax, ay);
  ctx.lineTo(bx, by);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
}

// Decode RLE grid string from C++ server: pairs of (char code, count)
function drawScene() {
  ctx.fillStyle = '#090d12';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  if (!state) {
    requestAnimationFrame(drawScene);
    return;
  }

  const cellMm = 50;
  const centerIdx = 180;
  const showCov = document.getElementById('chkCov').checked;

  // 1. Draw SLAM + Ultrasonic Low-Obstacle + Camera Coverage Grid
  if (state.map && state.map.rle) {
    const {c0, r0, w, h, rle} = state.map;
    const cellPx = Math.ceil(cellMm * camZoom);
    let col = 0, row = 0;
    let i = 0;
    while (i < rle.length) {
      const ch = rle[i++];
      let num = 0;
      while (i < rle.length && rle[i] >= '0' && rle[i] <= '9') {
        num = num * 10 + (rle.charCodeAt(i++) - 48);
      }
      if (num === 0) num = 1;

      if (ch !== '?') {
        let color = '#161f29';
        if (ch === '#') color = '#e6edf3';
        else if (ch === 'U') color = '#ff6b35';
        else if (ch === ',' && showCov) color = '#173f26';
        ctx.fillStyle = color;

        let rem = num;
        while (rem > 0) {
          const span = Math.min(rem, w - col);
          const worldX = ((c0 + col) - centerIdx) * cellMm - cellMm * 0.5;
          const worldY = (centerIdx - (r0 + row)) * cellMm + cellMm * 0.5;
          const [sx, sy] = worldToScreen(worldX, worldY);
          ctx.fillRect(sx, sy, Math.ceil(span * cellMm * camZoom), cellPx);
          rem -= span;
          col += span;
          if (col >= w) { col = 0; row++; }
        }
      } else {
        const total = col + num;
        row += Math.floor(total / w);
        col = total % w;
      }
    }
  }

  // Subtle metric 1m grid lines
  ctx.strokeStyle = 'rgba(48, 54, 61, 0.45)';
  ctx.lineWidth = 1;
  for (let m = -8000; m <= 8000; m += 1000) {
    const [x0, y0] = worldToScreen(m, -8000);
    const [x1, y1] = worldToScreen(m,  8000);
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    const [hx0, hy0] = worldToScreen(-8000, m);
    const [hx1, hy1] = worldToScreen( 8000, m);
    ctx.beginPath(); ctx.moveTo(hx0, hy0); ctx.lineTo(hx1, hy1); ctx.stroke();
  }

  // 2. Draw Home Base (0,0) Drop-Off Zone
  if (state.base) {
    const [bx, by] = worldToScreen(state.base[0], state.base[1]);
    ctx.beginPath();
    ctx.arc(bx, by, 260 * camZoom, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(63, 185, 80, 0.14)';
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#3fb950';
    ctx.stroke();
  }

  // 3. Draw Top-Mounted Camera FoV Trapezoid ahead of Robot
  if (state.pose && state.cam) {
    const {x, y, yaw} = state.pose;
    const halfFov = (state.cam.fovDeg * 0.5) * Math.PI / 180.0;
    const rMin = state.cam.minMm, rMax = state.cam.maxMm;
    const p1 = worldToScreen(x + Math.cos(yaw + halfFov)*rMin, y + Math.sin(yaw + halfFov)*rMin);
    const p2 = worldToScreen(x + Math.cos(yaw + halfFov)*rMax, y + Math.sin(yaw + halfFov)*rMax);
    const p3 = worldToScreen(x + Math.cos(yaw - halfFov)*rMax, y + Math.sin(yaw - halfFov)*rMax);
    const p4 = worldToScreen(x + Math.cos(yaw - halfFov)*rMin, y + Math.sin(yaw - halfFov)*rMin);
    ctx.beginPath();
    ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]);
    ctx.lineTo(p3[0], p3[1]); ctx.lineTo(p4[0], p4[1]);
    ctx.closePath();
    ctx.fillStyle = 'rgba(88, 166, 255, 0.11)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(88, 166, 255, 0.40)';
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  // 3b. Draw Live Front / Left / Right HC-SR04 Ultrasonic Cones
  if (document.getElementById('chkUsCones').checked && state.pose && state.esp && state.esp.us) {
    drawUltrasonicCone(state.pose, 125,    0,  0,             state.esp.us[0], 220);
    drawUltrasonicCone(state.pose,   0,  100,  Math.PI * 0.5, state.esp.us[1], 190);
    drawUltrasonicCone(state.pose,   0, -100, -Math.PI * 0.5, state.esp.us[2], 190);
  }

  // 4. Draw Live LiDAR Point Cloud
  if (document.getElementById('chkRays').checked && state.scan) {
    ctx.fillStyle = '#ff7b72';
    for (let i = 0; i + 1 < state.scan.length; i += 2) {
      const [sx, sy] = worldToScreen(state.scan[i], state.scan[i+1]);
      ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
    }
  }

  // 5. Draw Smoothed Theta* Planned Path
  if (state.path && state.path.length >= 4) {
    ctx.beginPath();
    for (let i = 0; i + 1 < state.path.length; i += 2) {
      const [px, py] = worldToScreen(state.path[i], state.path[i+1]);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.strokeStyle = '#58a6ff';
    ctx.lineWidth = 2.5;
    ctx.stroke();
  }

  // 6. Draw Detected Crumpled Paper Balls
  if (state.papers) {
    for (const p of state.papers) {
      if (p.st === 2) continue; // Already collected
      const [px, py] = worldToScreen(p.x, p.y);
      ctx.beginPath();
      ctx.arc(px, py, Math.max(5, 55 * camZoom), 0, Math.PI * 2);
      ctx.fillStyle = p.st === 1 ? '#ffa657' : '#f0883e';
      ctx.fill();
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = '#fff';
      ctx.font = 'bold 11px Segoe UI';
      ctx.fillText('#' + p.id, px + 8, py - 6);
    }
  }

  // 7. Draw Mecanum Robot Chassis (250mm x 200mm)
  if (state.pose) {
    const [rx, ry] = worldToScreen(state.pose.x, state.pose.y);
    ctx.save();
    ctx.translate(rx, ry);
    ctx.rotate(-state.pose.yaw);
    const lenPx = 250 * camZoom;
    const widPx = 200 * camZoom;
    ctx.fillStyle = '#1f6feb';
    ctx.strokeStyle = '#79c0ff';
    ctx.lineWidth = 2;
    ctx.fillRect(-lenPx * 0.5, -widPx * 0.5, lenPx, widPx);
    ctx.strokeRect(-lenPx * 0.5, -widPx * 0.5, lenPx, widPx);

    // Heading arrow
    ctx.strokeStyle = '#ffea7f';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(lenPx * 0.72, 0);
    ctx.stroke();
    ctx.restore();
  }

  requestAnimationFrame(drawScene);
}
requestAnimationFrame(drawScene);

let pickDistSynced = false;

async function pollState() {
  const ctrl = new AbortController();
  const tid = setTimeout(() => ctrl.abort(), 400);
  try {
    const res = await fetch('/api/state', {signal: ctrl.signal});
    if (res.ok) {
      state = await res.json();
      updateHud(state);
    }
  } catch (e) {}
  clearTimeout(tid);
  setTimeout(pollState, 50);
}
pollState();

function updateHud(s) {
  const badge = document.getElementById('connBadge');
  if (s.simMode) {
    badge.className = 'badge ok';
    badge.textContent = 'SIMULATOR';
    document.getElementById('pingTxt').textContent = 'Internal 60 Hz';
  } else if (s.esp.connected) {
    badge.className = 'badge ok';
    badge.textContent = 'ESP32 ONLINE';
    document.getElementById('pingTxt').textContent = `${s.esp.ip} (${s.esp.rttMs.toFixed(1)} ms)`;
    const ipEl = document.getElementById('espIp');
    if (document.activeElement !== ipEl && s.esp.ip && ipEl.value !== s.esp.ip) {
      ipEl.value = s.esp.ip;
    }
  } else {
    badge.className = 'badge err';
    badge.textContent = 'SEARCHING ESP32...';
    document.getElementById('pingTxt').textContent = 'Waiting for UDP :8888';
  }

  document.getElementById('lidarHzTxt').textContent = s.esp.lidarHz.toFixed(1) + ' Hz';
  document.getElementById('stageTxt').textContent = s.stageText;
  document.getElementById('covTxt').textContent = s.coverage.toFixed(1) + '%';
  document.getElementById('covBar').style.width = Math.min(100, s.coverage) + '%';

  const totalPapers = s.papers ? s.papers.length : 0;
  document.getElementById('pickedTxt').textContent = `${s.collected} / ${totalPapers}`;

  const deg = (s.pose.yaw * 180 / Math.PI).toFixed(1);
  document.getElementById('poseTxt').textContent =
    `X=${Math.round(s.pose.x)} mm, Y=${Math.round(s.pose.y)} mm, Yaw=${deg}°`;

  for (let i = 0; i < 4; i++) {
    document.getElementById('w' + i).textContent = s.esp.rpm[i];
    const signStr = s.esp.sign[i] < 0 ? ' (inv)' : '';
    document.getElementById('p' + i).textContent = `PWM: ${s.esp.pwm[i]}${signStr}`;
  }

  document.getElementById('usTxt').textContent =
    s.esp.us.map(mm => mm >= 1980 ? '>200 cm' : Math.round(mm / 10) + ' cm').join(' / ');
  document.getElementById('secTxt').textContent =
    `${s.esp.sec[0]} / ${s.esp.sec[1]} / ${s.esp.sec[2]} / ${s.esp.sec[3]} mm`;

  const sf = s.esp.safety;
  const safeEl = document.getElementById('safeTxt');
  if (sf === 0 && !s.esp.mappedTurnBlocked) {
    safeEl.style.color = '#3fb950';
    safeEl.textContent = 'Clear';
  } else {
    safeEl.style.color = '#ff7b72';
    const parts = [];
    if (sf & 1) parts.push('Front');
    if (sf & 2) parts.push('Rear');
    if (sf & 4) parts.push('Left');
    if (sf & 8) parts.push('Right');
    if (sf & 16) parts.push('Spin');
    if (sf & 32) parts.push('LiDAR stale (speed capped)');
    if (s.esp.mappedTurnBlocked) parts.push('Turn near mapped obstacle');
    safeEl.textContent = 'Blocked: ' + parts.join(', ');
  }

  document.getElementById('armTaskTxt').textContent =
    s.armTask.action === 0 ? 'NONE' :
    (s.armTask.action === 1
      ? `PICK_UP (${s.armTask.distFromUsCm.toFixed(1)} cm)`
      : `UNLOAD (${s.armTask.distFromUsCm.toFixed(1)} cm)`);

  const chkAuto = document.getElementById('chkAutoArm');
  if (typeof s.autoSimArm === 'boolean' && document.activeElement !== chkAuto) {
    chkAuto.checked = s.autoSimArm;
  }

  const camEl = document.getElementById('liveCamTxt');
  if (s.liveCam && s.liveCam.valid) {
    camEl.style.color = '#3fb950';
    const ySign = s.liveCam.yCm >= 0 ? '+' : '';
    camEl.textContent = `x=${s.liveCam.xCm.toFixed(1)} cm, y=${ySign}${s.liveCam.yCm.toFixed(1)} cm`;
  } else {
    camEl.style.color = '#8b949e';
    camEl.textContent = 'None';
  }

  document.getElementById('alignStatTxt').textContent = s.visualPickStatus || 'Idle';
  const capLat = s.visionCaptureLatencyMs, sendLat = s.visionSendLatencyMs;
  document.getElementById('visionLatTxt').textContent =
    (typeof capLat === 'number' && capLat >= 0 ? `capture->PC ${capLat.toFixed(0)} ms` : 'capture->PC n/a') +
    (typeof sendLat === 'number' && sendLat >= 0 ? `, POST ${sendLat.toFixed(0)} ms` : '');

  // Take the pick distance from the server once, so that pushTuning() (sent by any
  // tuning control) does not overwrite it with the slider's HTML default.
  if (!pickDistSynced && typeof s.visualPickDistCm === 'number') {
    const pickRange = document.getElementById('pickDistRange');
    if (typeof s.pickMinCm === 'number') pickRange.min = s.pickMinCm;
    if (typeof s.pickMaxCm === 'number') pickRange.max = s.pickMaxCm;
    pickRange.value = s.visualPickDistCm;
    document.getElementById('pickDistVal').textContent = s.visualPickDistCm.toFixed(1) + ' cm';
    pickDistSynced = true;
  }

  const armHwNames = ['IDLE', 'BUSY (Moving)', 'DONE_OK', 'DONE_FAIL'];
  const armHwEl = document.getElementById('armHwTxt');
  const stCode = s.esp.armStatus || 0;
  armHwEl.textContent = armHwNames[stCode] || ('CODE ' + stCode);
  armHwEl.style.color = stCode === 1 ? '#d29922' : (stCode === 2 ? '#3fb950' : (stCode === 3 ? '#ff7b72' : '#c9d1d9'));
}
</script>
</body>
</html>
)HTML";

} // namespace rc
