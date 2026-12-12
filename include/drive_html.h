#pragma once
#include <Arduino.h>

/* Remote-control page. Served at /drive, same PROGMEM trick as the
 * monitor dashboard. Mobile-first: it is meant to be held in one hand. */

static const char DRIVE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="color-scheme" content="dark">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>BalanceBot · Drive</title>
<style>
  :root{
    --bg:#0d1117; --panel:#151b23; --panel2:#1c232d; --line:#2a323d;
    --fg:#e6edf3; --dim:#8b949e; --acc:#58a6ff;
    --ok:#3fb950; --warn:#d29922; --err:#f85149;
  }
  *{box-sizing:border-box}
  html,body{height:100%}
  body{margin:0;background:var(--bg);color:var(--fg);overflow:hidden;
    font:14px/1.5 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;
    -webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent}
  header{display:flex;align-items:center;gap:10px;padding:10px 14px;
    border-bottom:1px solid var(--line);background:var(--panel)}
  a.back{color:var(--dim);text-decoration:none;font-size:11px;letter-spacing:.12em;
    border:1px solid var(--line);border-radius:99px;padding:4px 10px}
  a.back:hover{color:var(--fg)}
  .spacer{margin-left:auto}
  .dot{width:9px;height:9px;border-radius:50%;background:#39414d;transition:.15s}
  .dot.on{background:var(--ok);box-shadow:0 0 10px var(--ok)}
  .dot.off{background:var(--err)}
  .badge{padding:4px 12px;border-radius:7px;font-size:11px;letter-spacing:.14em;
    border:1px solid var(--line);background:var(--panel2);color:var(--dim)}
  .badge.armed{color:var(--ok);border-color:#1f3d29;background:#0f2418}
  .badge.failsafe{color:var(--err);border-color:#4a1c1c;background:#26100f}
  .badge.calibrating{color:var(--warn);border-color:#3d3115;background:#241f0f}

  main{height:calc(100% - 45px);display:flex;flex-direction:column;
    align-items:center;justify-content:space-between;padding:12px;gap:10px}

  .readout{display:flex;gap:26px;align-items:baseline;justify-content:center;
    width:100%;max-width:460px}
  .ro{text-align:center}
  .ro .k{font-size:9px;letter-spacing:.16em;color:var(--dim)}
  .ro b{font-size:22px;font-weight:600;font-variant-numeric:tabular-nums}
  .ro.main b{font-size:34px}

  .pad{position:relative;width:min(68vw,300px);height:min(68vw,300px);
    border-radius:50%;border:1px solid var(--line);
    background:radial-gradient(circle at 50% 50%,#1a212b 0%,#10151b 72%);
    touch-action:none;display:flex;align-items:center;justify-content:center;
    flex:0 0 auto}
  .pad::before,.pad::after{content:"";position:absolute;background:#222a34}
  .pad::before{width:1px;height:76%;left:50%;top:12%}
  .pad::after{height:1px;width:76%;top:50%;left:12%}
  .knob{position:absolute;width:74px;height:74px;border-radius:50%;pointer-events:none;
    background:radial-gradient(circle at 34% 28%,#7cc0ff,#2f6fb5 70%,#255a94);
    box-shadow:0 6px 20px rgba(0,0,0,.6),inset 0 0 0 1px rgba(255,255,255,.18)}
  .cross{position:absolute;font-size:9px;color:#4a5563;letter-spacing:.1em}
  .cross.n{top:8px} .cross.s{bottom:8px} .cross.w{left:8px} .cross.e{right:8px}

  .btns{display:grid;grid-template-columns:1fr 1fr 1.4fr;gap:8px;
    width:100%;max-width:460px}
  button{font:inherit;font-weight:600;letter-spacing:.08em;padding:13px 6px;
    border-radius:9px;border:1px solid var(--line);background:var(--panel2);
    color:var(--fg);cursor:pointer;transition:.1s}
  button:active{transform:translateY(1px);filter:brightness(1.25)}
  button.arm{color:var(--ok);border-color:#1f3d29}
  button.dis{color:var(--warn);border-color:#3d3115}
  button.stop{color:#fff;background:#8c1f1a;border-color:#b3261e;font-size:15px}
  button.stop:active{background:#c62828}

  .hint{font-size:10px;color:#4a5563;letter-spacing:.08em;text-align:center}
  @media (min-width:760px){
    .pad{width:min(40vw,340px);height:min(40vw,340px)}
    main{flex-direction:row;flex-wrap:wrap;justify-content:center;align-content:center;gap:28px}
    .readout{order:-1;flex-basis:100%}
    .btns{flex-basis:100%}
  }
</style>
</head>
<body>

<header>
  <a class="back" href="/">&larr; MONITOR</a>
  <div class="spacer"></div>
  <div id="link" class="dot off" title="command link"></div>
  <div id="mode" class="badge">BOOT</div>
</header>

<main>
  <div class="readout">
    <div class="ro main"><div class="k">PITCH</div><b id="pitch">0.0</b></div>
    <div class="ro"><div class="k">LEAN</div><b id="leanv">+0.0</b></div>
    <div class="ro"><div class="k">YAW</div><b id="yawv">+0</b></div>
  </div>

  <div id="pad" class="pad">
    <span class="cross n">FWD</span>
    <span class="cross s">BACK</span>
    <span class="cross w">L</span>
    <span class="cross e">R</span>
    <div id="knob" class="knob"></div>
  </div>

  <div class="btns">
    <button class="arm" onclick="cmd('a')">ARM</button>
    <button class="dis" onclick="cmd('d')">DISARM</button>
    <button class="stop" onclick="stopAll()">STOP</button>
  </div>

  <div class="hint">drag the pad &middot; WASD or arrow keys &middot; space = stop</div>
</main>

<script>
"use strict";
const $ = id => document.getElementById(id);
const pad = $("pad"), knob = $("knob");

const MAX_LEAN = 6.0;     // deg, must match RC_MAX_LEAN_DEG
const MAX_YAW  = 140.0;   // deg/s, must match RC_MAX_YAW_DPS

let ax = 0, ay = 0;                       // stick, -1..1
let kx = 0, ky = 0;                       // keyboard
let dragging = false;
let lastVec = [9, 9], lastSend = 0;
let inflight = false;

const clamp = (v, a, b) => v < a ? a : (v > b ? b : v);
const vec = () => [clamp(ax + kx, -1, 1), clamp(ay + ky, -1, 1)];

function draw(){
  const r = pad.clientWidth / 2;
  const v = vec();
  knob.style.transform =
    "translate(" + (v[0] * r * 0.62) + "px," + (v[1] * r * 0.62) + "px)";
}

function fromEvent(e){
  const b = pad.getBoundingClientRect();
  let dx = (e.clientX - (b.left + b.width / 2)) / (b.width / 2);
  let dy = (e.clientY - (b.top + b.height / 2)) / (b.height / 2);
  const m = Math.hypot(dx, dy);
  if (m > 1) { dx /= m; dy /= m; }
  ax = dx; ay = dy;
}

pad.addEventListener("pointerdown", e => {
  dragging = true;
  try { pad.setPointerCapture(e.pointerId); } catch (_) {}
  fromEvent(e); draw();
});
pad.addEventListener("pointermove", e => {
  if (!dragging) return;
  fromEvent(e); draw();
});
["pointerup", "pointercancel", "pointerleave"].forEach(ev =>
  pad.addEventListener(ev, () => {
    if (!dragging) return;
    dragging = false; ax = 0; ay = 0; draw();
  }));

const keys = Object.create(null);
addEventListener("keydown", e => {
  const k = e.key.toLowerCase();
  if (["arrowup","arrowdown","arrowleft","arrowright"," "].indexOf(k) >= 0)
    e.preventDefault();
  if (k === " ") { stopAll(); return; }
  keys[k] = true; keysChanged();
});
addEventListener("keyup", e => { keys[e.key.toLowerCase()] = false; keysChanged(); });

function keysChanged(){
  kx = ((keys["d"] || keys["arrowright"]) ? 1 : 0) -
       ((keys["a"] || keys["arrowleft"])  ? 1 : 0);
  ky = ((keys["s"] || keys["arrowdown"])  ? 1 : 0) -
       ((keys["w"] || keys["arrowup"])    ? 1 : 0);
  draw();
}

function stopAll(){
  ax = ay = kx = ky = 0;
  dragging = false;
  draw();
  lastVec = [9, 9];
  lastSend = 0;
  pump();
}

function setLink(ok){
  const el = $("link");
  el.className = "dot " + (ok ? "on" : "off");
}

async function pump(){
  if (inflight) return;

  const v = vec();
  const now = Date.now();
  const moved = Math.abs(v[0] - lastVec[0]) > 0.03 ||
                Math.abs(v[1] - lastVec[1]) > 0.03;

  /* Send while the stick moves, and at least every 150 ms so the robot's
     dead-man timer stays satisfied. Stop sending and it stops moving. */
  if (!moved && now - lastSend < 150) return;
  lastVec = v;
  lastSend = now;

  const lean = -v[1] * MAX_LEAN;   // stick up = lean forward
  const yaw  = -v[0] * MAX_YAW;    // stick right = turn right
  $("leanv").textContent = (lean >= 0 ? "+" : "") + lean.toFixed(1);
  $("yawv").textContent  = (yaw  >= 0 ? "+" : "") + yaw.toFixed(0);

  inflight = true;
  try {
    await fetch("/api/drive?l=" + lean.toFixed(2) + "&y=" + yaw.toFixed(1),
                {cache: "no-store"});
    setLink(true);
  } catch (_) {
    setLink(false);
  } finally {
    inflight = false;
  }
}
setInterval(pump, 40);

async function cmd(c){
  try {
    await fetch("/api/cmd?c=" + encodeURIComponent(c), {cache: "no-store"});
  } catch (_) {}
  pollState();
}

/* One /api/state in flight at a time. The old bare setInterval(200) fired
 * regardless: against this AP's ~500 ms round trip that kept two or three
 * requests queued permanently, so the readout showed a value from several
 * requests ago and the connection spent its life backed up. Self-
 * rescheduling after each reply keeps the pace honest instead. */
let pollBusy = false;
let pollTimer = null;

async function pollState(){
  if (pollBusy || document.hidden) return;
  pollBusy = true;
  try {
    const s = await (await fetch("/api/state", {cache: "no-store"})).json();
    const m = $("mode");
    m.textContent = s.mode;
    m.className = "badge " + s.mode.toLowerCase();
    $("pitch").textContent = (s.pitch >= 0 ? "+" : "") + s.pitch.toFixed(1);
    if (s.rc === false) setLink(false);
  } catch (_) {
    setLink(false);
  } finally {
    pollBusy = false;
    clearTimeout(pollTimer);
    pollTimer = setTimeout(pollState, 200);
  }
}
pollState();

/* A hidden tab stops sending, which trips the robot's dead-man timer. */
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopAll();
});

draw();
pollState();
</script>
</body>
</html>
)HTML";
