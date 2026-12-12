#pragma once
#include <Arduino.h>

/* Single-file dashboard, served straight out of flash.
 * Kept as one string so there is no LittleFS image to build or upload. */

static const char DASHBOARD_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark">
<title>BalanceBot</title>
<style>
  :root{
    --bg:#0d1117; --panel:#151b23; --panel2:#1c232d; --line:#2a323d;
    --fg:#e6edf3; --dim:#8b949e; --acc:#58a6ff;
    --ok:#3fb950; --warn:#d29922; --err:#f85149;
  }
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);
    font:14px/1.5 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;
    -webkit-font-smoothing:antialiased}
  header{display:flex;align-items:center;gap:12px;padding:14px 18px;
    border-bottom:1px solid var(--line);background:var(--panel)}
  header h1{margin:0;font-size:14px;letter-spacing:.18em;font-weight:600}
  header h1 span{color:var(--acc)}
  .pill{margin-left:auto;padding:3px 10px;border-radius:99px;font-size:11px;
    letter-spacing:.1em;border:1px solid var(--line);color:var(--dim)}
  .pill.ok{color:var(--ok);border-color:#1f3d29;background:#0f2418}
  .pill.err{color:var(--err);border-color:#4a1c1c;background:#26100f}
  .pill.go{margin-left:8px;color:var(--acc);border-color:#1f3550;
    background:#0d1a2b;text-decoration:none}
  .pill.go:hover{background:#122437}
  main{padding:16px;display:grid;gap:14px;
    grid-template-columns:repeat(auto-fit,minmax(300px,1fr));max-width:1200px;margin:0 auto}
  .card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:16px}
  .card.wide{grid-column:1/-1}
  .warnbar{display:flex;align-items:center;justify-content:center;gap:12px;
    padding:9px 16px;background:#241f0f;border-bottom:1px solid #3d3115;
    color:var(--warn);font-size:12px;letter-spacing:.05em;flex-wrap:wrap}
  .warnbar.hide{display:none}
  .warnbar button{padding:4px 12px;font-size:10px;letter-spacing:.12em}
  .k{font-size:10px;letter-spacing:.16em;color:var(--dim);margin-bottom:6px}
  .hero{display:flex;align-items:flex-end;gap:26px;flex-wrap:wrap}
  .big{font-size:52px;line-height:1;font-weight:600;font-variant-numeric:tabular-nums}
  .big span{font-size:18px;color:var(--dim);margin-left:4px}
  .mid{font-size:26px;line-height:1;font-variant-numeric:tabular-nums;color:var(--dim)}
  .badge{margin-left:auto;padding:6px 14px;border-radius:8px;font-size:12px;
    letter-spacing:.14em;border:1px solid var(--line);background:var(--panel2)}
  .badge.armed{color:var(--ok);border-color:#1f3d29;background:#0f2418}
  .badge.failsafe{color:var(--err);border-color:#4a1c1c;background:#26100f}
  .badge.calibrating{color:var(--warn);border-color:#3d3115;background:#241f0f}
  .track{position:relative;height:10px;border-radius:99px;background:var(--panel2);
    margin:18px 0 10px;overflow:hidden;border:1px solid var(--line)}
  .track .mid-line{position:absolute;left:50%;top:0;bottom:0;width:1px;background:var(--line)}
  .track .needle{position:absolute;top:-2px;width:4px;height:14px;border-radius:2px;
    background:var(--acc);transition:left .09s linear;left:50%}
  canvas{width:100%;height:120px;display:block}
  .imu{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:14px 20px}
  .axis b{font-size:19px;font-weight:600;font-variant-numeric:tabular-nums}
  .axis b small{font-size:11px;color:var(--dim);margin-left:3px;font-weight:400}
  .bar{position:relative;height:5px;border-radius:99px;background:var(--panel2);
    margin-top:5px;overflow:hidden}
  .bar span{position:absolute;top:0;bottom:0;left:50%;width:0;background:var(--acc);
    border-radius:99px;transition:left .09s linear,width .09s linear}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(92px,1fr));gap:12px}
  .stat b{display:block;font-size:17px;font-weight:600;font-variant-numeric:tabular-nums}
  .stat.jit b.hot{color:var(--warn)}
  .stat.jit b.bad{color:var(--err)}
  .btns{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:10px}
  button{font:inherit;font-weight:600;letter-spacing:.08em;padding:12px;
    border-radius:8px;border:1px solid var(--line);background:var(--panel2);
    color:var(--fg);cursor:pointer;transition:.12s}
  button:hover{background:#232c38;border-color:#3a4552}
  button:active{transform:translateY(1px)}
  button.arm{color:var(--ok);border-color:#1f3d29}
  button.stop{color:var(--err);border-color:#4a1c1c}
  button.ghost{color:var(--dim)}
  .slider{display:grid;grid-template-columns:56px 1fr 66px;align-items:center;gap:12px;
    margin-bottom:12px}
  .slider label{font-size:12px;color:var(--dim);letter-spacing:.08em}
  .slider output{text-align:right;font-variant-numeric:tabular-nums}
  input[type=range]{-webkit-appearance:none;appearance:none;height:4px;border-radius:99px;
    background:var(--line);outline:none}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:16px;height:16px;
    border-radius:50%;background:var(--acc);cursor:pointer;border:2px solid var(--panel)}
  input[type=range]::-moz-range-thumb{width:14px;height:14px;border-radius:50%;
    background:var(--acc);cursor:pointer;border:2px solid var(--panel)}
  pre#log{background:#0a0e13;border:1px solid var(--line);border-radius:8px;
    padding:10px;margin:0;height:110px;overflow:auto;font-size:12px;color:var(--dim);
    white-space:pre-wrap}
  footer{text-align:center;color:#4a5563;font-size:11px;padding:10px 0 22px}
</style>
</head>
<body>

<header>
  <h1>BALANCE<span>BOT</span></h1>
  <div id="link" class="pill">CONNECTING</div>
  <a class="pill go" href="/drive">DRIVE &rarr;</a>
</header>

<div id="imuwarn" class="warnbar hide">
  <span id="imuwarnmsg">IMU OFFLINE &mdash; no answer on I2C. Retrying every 2 s.</span>
  <button onclick="scanBus()">SCAN BUS</button>
</div>

<main>
  <section class="card hero wide">
    <div>
      <div class="k">PITCH</div>
      <div id="pitch" class="big">0.00<span>&deg;</span></div>
    </div>
    <div>
      <div class="k">RATE</div>
      <div id="rate" class="mid">0.0&deg;/s</div>
    </div>
    <div class="badge" id="mode">BOOT</div>
    <div style="flex:1"></div>
    <div style="min-width:260px;flex:2">
      <div class="track"><div class="mid-line"></div><div class="needle" id="needle"></div></div>
      <div class="k" style="display:flex;justify-content:space-between;margin:0">
        <span>-45&deg;</span><span>0</span><span>+45&deg;</span>
      </div>
    </div>
  </section>

  <section class="card wide">
    <div class="k">PITCH &mdash; last 60 s</div>
    <canvas id="scope"></canvas>
  </section>

  <section class="card wide">
    <div class="k" style="display:flex;justify-content:space-between;align-items:center">
      <span>IMU &mdash; RAW AXES</span>
      <button style="padding:4px 12px;font-size:10px;letter-spacing:.12em"
              onclick="scanBus()">SCAN BUS</button>
    </div>
    <div class="imu">
      <div class="axis"><span class="k">ACCEL X</span>
        <b id="ax">0.00<small>g</small></b>
        <div class="bar"><span id="bax"></span></div></div>
      <div class="axis"><span class="k">ACCEL Y</span>
        <b id="ay">0.00<small>g</small></b>
        <div class="bar"><span id="bay"></span></div></div>
      <div class="axis"><span class="k">ACCEL Z</span>
        <b id="az">0.00<small>g</small></b>
        <div class="bar"><span id="baz"></span></div></div>
      <div class="axis"><span class="k">GYRO X</span>
        <b id="gx">0.0<small>&deg;/s</small></b>
        <div class="bar"><span id="bgx"></span></div></div>
      <div class="axis"><span class="k">GYRO Y</span>
        <b id="gy">0.0<small>&deg;/s</small></b>
        <div class="bar"><span id="bgy"></span></div></div>
      <div class="axis"><span class="k">GYRO Z</span>
        <b id="gz">0.0<small>&deg;/s</small></b>
        <div class="bar"><span id="bgz"></span></div></div>
    </div>
    <div class="stats" style="margin-top:16px">
      <div class="stat"><span class="k">ACC TILT</span><b id="acc">&mdash;</b></div>
      <div class="stat"><span class="k">ROLL</span><b id="roll">0.0&deg;</b></div>
      <div class="stat"><span class="k">YAW RATE</span><b id="yaw">0.0&deg;/s</b></div>
      <div class="stat"><span class="k">SAMPLE</span><b id="sdt">0.0ms</b></div>
      <div class="stat"><span class="k">SEQ</span><b id="seq">0</b></div>
    </div>
  </section>

  <section class="card">
    <div class="k">LOOP</div>
    <div class="stats">
      <div class="stat"><span class="k">HZ</span><b id="hz">0</b></div>
      <div class="stat jit"><span class="k">JITTER</span><b id="jit">0</b></div>
      <div class="stat"><span class="k">LOOPS</span><b id="loops">0</b></div>
      <div class="stat"><span class="k">FAULTS</span><b id="faults">0</b></div>
      <div class="stat"><span class="k">UPTIME</span><b id="up">0s</b></div>
    </div>
  </section>

  <section class="card">
    <div class="k">COMMAND</div>
    <div class="btns">
      <button class="arm"   onclick="send('a')">ARM</button>
      <button class="stop"  onclick="send('d')">DISARM</button>
      <button onclick="send('z')">ZERO</button>
      <button onclick="send('S')">SAVE</button>
      <button onclick="send('c')">CALIBRATE</button>
      <button class="ghost" onclick="killWifi()">WIFI OFF</button>
    </div>
  </section>

  <section class="card">
    <div class="k">TARGET LEAN</div>
    <div class="slider">
      <label>SP</label>
      <input type="range" id="tsp" min="-8" max="8" step="0.05" value="0">
      <output id="tspv">0.0&deg;</output>
    </div>
    <div class="k" style="margin-top:14px">GAINS</div>
    <div class="slider">
      <label>Kp</label>
      <input type="range" id="kp" min="0" max="0.5" step="0.005" value="0.120">
      <output id="kpv">0.120</output>
    </div>
    <div class="slider">
      <label>Ki</label>
      <input type="range" id="ki" min="0" max="0.2" step="0.005" value="0.030">
      <output id="kiv">0.030</output>
    </div>
    <div class="slider">
      <label>Kd</label>
      <input type="range" id="kd" min="0" max="0.03" step="0.0005" value="0.012">
      <output id="kdv">0.0120</output>
    </div>
    <div class="k" style="margin-top:14px">DRIVE MODEL</div>
    <div class="slider">
      <label>KICK</label>
      <input type="range" id="kick" min="0" max="0.25" step="0.005" value="0.045">
      <output id="kickv">0.045</output>
    </div>
    <div class="slider">
      <label>SLEW</label>
      <input type="range" id="slew" min="2" max="60" step="1" value="25">
      <output id="slewv">25</output>
    </div>
    <div class="slider">
      <label>FILTER</label>
      <input type="range" id="ftau" min="0.1" max="6" step="0.05" value="0.35">
      <output id="ftauv">0.35s</output>
    </div>
  </section>

  <section class="card wide">
    <div class="k">CONSOLE</div>
    <pre id="log">ready</pre>
  </section>
</main>

<footer>ESP32-S3 &middot; core 1 input / core 0 output &middot; MPU6050 &middot; DRV8833</footer>

<script>
"use strict";
const $ = id => document.getElementById(id);
const MAXH = 240;
let hist = [];
let paused = false;

function api(path){
  return fetch(path, {cache:"no-store"}).then(r => {
    if(!r.ok) throw new Error(r.status);
    return r;
  });
}

function log(s){
  const el = $("log");
  el.textContent = (s + "\n" + el.textContent).split("\n").slice(0, 40).join("\n");
}

function send(c){
  api("/api/cmd?c=" + encodeURIComponent(c))
    .then(r => r.text())
    .then(t => { log("> " + c + "  " + t.trim()); poll(); })
    .catch(() => log("! link lost"));
}

function killWifi(){
  if(!confirm("Turn the robot's Wi-Fi off? The dashboard will disconnect.")) return;
  send("x");
}

async function scanBus(){
  try{
    const r = await (await api("/api/scan")).json();
    if(r.busy){ log("! scan skipped: sampler is running"); }
    else if(r.n === 0){
      log("! scan: nothing on I2C. Check 3V3/GND, SDA=8, SCL=9, AD0->GND, pull-ups.");
    }else{
      const names = r.addrs.map(a => a === "0x68" ? "0x68 (MPU6050)" :
                                    a === "0x69" ? "0x69 (AD0 high!)" : a);
      log("> scan: " + names.join("  "));
    }
  }catch(e){ log("! scan request failed"); }
}

function axis(id, bar, value, full, dec, unit){
  const v = Number(value);
  const el = $(id), b = $(bar);
  if(!isFinite(v)){ el.innerHTML = "&mdash;"; b.style.width = "0"; return; }
  el.innerHTML = (v < 0 ? "" : "+") + v.toFixed(dec) + "<small>" + unit + "</small>";
  const f = Math.max(-1, Math.min(1, v / full));
  b.style.left  = (50 + Math.min(0, f) * 50) + "%";
  b.style.width = (Math.abs(f) * 50) + "%";
}

function render(s){
  $("pitch").innerHTML = (s.pitch < 0 ? "" : "+") + s.pitch.toFixed(2) + "<span>&deg;</span>";
  $("rate").innerHTML  = (s.rate < 0 ? "" : "+") + s.rate.toFixed(1) + "&deg;/s";

  const m = $("mode");
  m.textContent = s.mode;
  m.className = "badge " + s.mode.toLowerCase();

  const p = Math.max(-45, Math.min(45, s.pitch));
  $("needle").style.left = (50 + p * (50 / 45)) + "%";

  const on = s.imu !== false;
  $("imuwarn").classList.toggle("hide", on);

  axis("ax", "bax", on ? s.ax : NaN, 2, 2, "g");
  axis("ay", "bay", on ? s.ay : NaN, 2, 2, "g");
  axis("az", "baz", on ? s.az : NaN, 2, 2, "g");
  axis("gx", "bgx", on ? s.gx : NaN, 250, 1, "&deg;/s");
  axis("gy", "bgy", on ? s.gy : NaN, 250, 1, "&deg;/s");
  axis("gz", "bgz", on ? s.gz : NaN, 250, 1, "&deg;/s");

  if(on){
    $("acc").innerHTML   = (s.acc < 0 ? "" : "+") + s.acc.toFixed(2) + "&deg;";
    $("roll").innerHTML = (s.roll < 0 ? "" : "+") + s.roll.toFixed(1) + "&deg;";
    $("yaw").innerHTML  = (s.yaw < 0 ? "" : "+") + s.yaw.toFixed(1) + "&deg;/s";
    $("sdt").innerHTML  = s.imu_dt.toFixed(1) + "ms";
    $("seq").textContent = s.seq;
  }else{
    $("acc").innerHTML   = "&mdash;";
    $("roll").innerHTML = "&mdash;";
    $("yaw").innerHTML  = "&mdash;";
    $("sdt").innerHTML  = "&mdash;";
    $("seq").textContent = "0";
  }

  $("hz").textContent     = s.hz.toFixed(0);
  $("jit").textContent    = s.jitter + "us";
  $("jit").className      = s.jitter > 3000 ? "bad" : (s.jitter > 800 ? "hot" : "");
  $("loops").textContent  = s.loops;
  $("faults").textContent = s.faults;
  $("up").textContent     = s.up + "s";

  sync("kp", "kpv", s.kp, 3);
  sync("ki", "kiv", s.ki, 3);
  sync("kd", "kdv", s.kd, 4);
  sync("kick", "kickv", s.kick, 3);
  sync("slew", "slewv", s.slew, 0);
  sync("ftau", "ftauv", s.ftau, 1);
  sync("tsp", "tspv", s.sp, 2);

  hist.push(s.pitch);
  if(hist.length > MAXH) hist.shift();
  draw();
}

/* Only push values into a slider while the user is not dragging it. */
function sync(id, out, value, dec){
  const el = $(id);
  if(document.activeElement === el) return;
  const v = Number(value);
  if(Math.abs(parseFloat(el.value) - v) > 1e-6) el.value = v;
  const unit = id === "tsp" ? "\u00B0" : (id === "ftau" ? "s" : "");
  $(out).textContent = v.toFixed(dec) + unit;
}

function draw(){
  const c = $("scope");
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = 120;
  if(c.width !== Math.round(w*dpr) || c.height !== Math.round(h*dpr)){
    c.width = Math.round(w*dpr);
    c.height = Math.round(h*dpr);
  }
  const g = c.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  g.strokeStyle = "#2a323d";
  g.lineWidth = 1;
  g.beginPath();
  g.moveTo(0, h/2 + 0.5);
  g.lineTo(w, h/2 + 0.5);
  g.stroke();

  for(let d = -30; d <= 30; d += 30){
    if(d === 0) continue;
    const y = h/2 - (d/45)*(h/2 - 6);
    g.beginPath();
    g.moveTo(0, y + 0.5);
    g.lineTo(w, y + 0.5);
    g.stroke();
  }

  if(hist.length < 2) return;

  g.strokeStyle = "#58a6ff";
  g.lineWidth = 1.6;
  g.lineJoin = "round";
  g.beginPath();
  for(let i = 0; i < hist.length; i++){
    const x = (i / (MAXH - 1)) * w;
    const v = Math.max(-45, Math.min(45, hist[i]));
    const y = h/2 - (v/45) * (h/2 - 6);
    if(i === 0) g.moveTo(x, y); else g.lineTo(x, y);
  }
  g.stroke();
}

/* One request in flight, 4 Hz, paused while the tab is hidden, 1 s backoff
 * after a failure. Faster polling only queued stale replies on this AP. */
const POLL_MS = 250;
let inFlight = false;
let pollTimer = null;

async function poll(){
  if (paused || inFlight) return;
  inFlight = true;
  try{
    const s = await (await api("/api/state")).json();
    render(s);
    $("link").textContent = "LIVE";
    $("link").className = "pill ok";
    schedule(POLL_MS);
  }catch(e){
    $("link").textContent = "LINK LOST";
    $("link").className = "pill err";
    schedule(1000);
  }finally{
    inFlight = false;
  }
}

function schedule(ms){
  clearTimeout(pollTimer);
  pollTimer = setTimeout(poll, ms);
}

function bind(id, out, dec, prefix){
  const el = $(id);
  const unit = prefix === "deg" ? "\u00B0" : (prefix === "fx" ? "s" : "");
  const show = () => {
    $(out).textContent = parseFloat(el.value).toFixed(dec) + unit;
  };
  el.addEventListener("input", show);
  el.addEventListener("change", () => {
    send((prefix === "deg" ? "t" : prefix === "fx" ? "f" : prefix) +
         parseFloat(el.value));
  });
  show();
}

bind("tsp", "tspv", 2, "deg");
bind("kp",  "kpv",  3, "p");
bind("ki",  "kiv",  3, "i");
bind("kd",  "kdv",  4, "k");
bind("kick", "kickv", 3, "j");
bind("slew", "slewv", 0, "w");
bind("ftau", "ftauv", 1, "fx");

document.addEventListener("visibilitychange", () => {
  paused = document.hidden;
  if (!paused) poll();     // resume immediately when the tab comes back
});

poll();
window.addEventListener("resize", draw);
</script>
</body>
</html>
)HTML";
