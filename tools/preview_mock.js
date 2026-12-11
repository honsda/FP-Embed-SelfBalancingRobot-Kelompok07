/* ---------------------------------------------------------------------
 *  Offline preview shim for both dashboard pages.
 *
 *  Not compiled into the firmware. tools/make_preview.js injects this into
 *  copies of the PROGMEM HTML so the pages run in a normal browser with
 *  fake telemetry. The browser never touches the network - window.fetch is
 *  replaced below.
 * ------------------------------------------------------------------- */
(function () {
  'use strict';

  var SIM = {
    mode:    'DISARMED',
    sp:      0.0,
    lean:    0.0,
    yaw:     0.0,
    kp:      0.120,
    ki:      0.030,
    kd:      0.012,
    kick:    0.045,
    slew:    25,
    ftau:    0.35,
    iLimit:  0.05,
    loops:   91234,
    faults:  0,
    seq:     88000,
    pitch:   0.8,
    rate:    0.0,
    jitter:  40,
    t:       0,
    lastRc:  0,
    boot:    Date.now()
  };

  function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

  function step() {
    SIM.t += 0.1;
    var t = SIM.t;

    if (SIM.mode === 'ARMED') {
      var osc = Math.sin(t * 1.7) * 0.9 +
                Math.sin(t * 0.31) * 1.6 +
                Math.sin(t * 5.3) * 0.22;
      SIM.pitch  = SIM.sp + SIM.lean + osc + (Math.random() - 0.5) * 0.35;
      SIM.rate   = (Math.cos(t * 1.7) * 1.53 + Math.cos(t * 0.31) * 0.5) * 6 +
                   (Math.random() - 0.5) * 6;
      SIM.jitter = Math.round(60 + Math.random() * 340);
    } else {
      SIM.pitch  = 0.8 + (Math.random() - 0.5) * 0.4;
      SIM.rate   = (Math.random() - 0.5) * 1.6;
      SIM.jitter = Math.round(18 + Math.random() * 55);
    }

    SIM.loops += 25;
    SIM.seq   += 50;
  }

  function exec(c) {
    c = (c || '').trim();
    if (!c) return 'unknown command\n';

    var key = c.charAt(0).toLowerCase();
    var arg = parseFloat(c.slice(1).replace(/[=: ]/g, ''));

    if (c.charAt(0) === 'S') {
      return 'saved: trim=' + SIM.sp.toFixed(2) + ' kp=' + SIM.kp.toFixed(3) +
             ' ki=' + SIM.ki.toFixed(3) + ' kd=' + SIM.kd.toFixed(4) + '\n';
    }

    switch (key) {
      case 'a':
        if (Math.abs(SIM.pitch - SIM.sp) > 10) {
          return 'arm refused: pitch ' + SIM.pitch.toFixed(1) +
                 ' - hold upright and still\n';
        }
        SIM.mode = 'ARMED';
        return 'arm requested\n';
      case 'd':
        SIM.mode = 'DISARMED';
        return 'disarm requested\n';
      case 'z':
        SIM.sp = +SIM.pitch.toFixed(2);
        return 'zeroing setpoint\n';
      case 't':
        SIM.sp = arg;
        return 'target = ' + arg.toFixed(2) + ' deg\n';
      case 'c':
        return 'calibrating gyro - hold still\n';
      case 'p':
        SIM.kp = arg;
        return 'gains kp=' + arg.toFixed(3) + '\n';
      case 'i':
        SIM.ki = arg;
        return 'gains ki=' + arg.toFixed(3) + '\n';
      case 'k':
        SIM.kd = arg;
        return 'gains kd=' + arg.toFixed(4) + '\n';
      case 'j':
        SIM.kick = arg;
        return 'kick = ' + arg.toFixed(3) + ' duty\n';
      case 'w':
        SIM.slew = arg;
        return 'slew = ' + arg.toFixed(1) + ' duty/s\n';
      case 'f':
        SIM.ftau = arg;
        return 'filter tau = ' + arg.toFixed(2) + ' s\n';
      case 'n':
        SIM.iLimit = arg;
        return 'i_limit = ' + arg.toFixed(3) + '\n';
      case 's':
        return '# mode=' + SIM.mode + ' pitch=' + SIM.pitch.toFixed(2) +
               ' loops=' + SIM.loops + ' jitter=' + SIM.jitter + ' us\n';
      case 'x':
        return 'wifi shutting down - power cycle to restore\n';
      default:
        return 'unknown command\n';
    }
  }

  function reply(body, type) {
    return Promise.resolve(new Response(body, {
      status: 200,
      headers: { 'Content-Type': type }
    }));
  }

  window.fetch = function (url) {
    var u = String(url);

    if (u.indexOf('/api/state') === 0) {
      step();
      var err = SIM.sp + SIM.lean - SIM.pitch;
      var out = clamp(SIM.kp * err * 0.5, -1, 1);
      var turn = clamp(0.004 * (SIM.yaw - 0), -0.4, 0.4);

      return reply(JSON.stringify({
        mode:   SIM.mode,
        pitch:  +SIM.pitch.toFixed(2),
        acc:    +(SIM.pitch + 0.15 * Math.sin(SIM.t * 0.4)).toFixed(2),
        rate:   +SIM.rate.toFixed(1),
        sp:     +(SIM.sp + SIM.lean).toFixed(2),
        out:    +out.toFixed(3),
        l:      +clamp(out - turn, -1, 1).toFixed(3),
        r:      +clamp(out + turn, -1, 1).toFixed(3),
        kp:     SIM.kp,
        ki:     SIM.ki,
        kd:     SIM.kd,
        kick:   SIM.kick,
        slew:   SIM.slew,
        ftau:   SIM.ftau,
        i_limit: SIM.iLimit,
        loops:  SIM.loops,
        faults: SIM.faults,
        seq:    SIM.seq,
        jitter: SIM.jitter,
        hz:     249 + Math.random() * 0.9,
        up:     Math.floor((Date.now() - SIM.boot) / 1000),
        rc:     (Date.now() - SIM.lastRc) < 400,
        ax:     +( 0.03 * Math.sin(SIM.t) + (Math.random()-0.5) * 0.01).toFixed(3),
        ay:     +(-0.02 + 0.01 * Math.sin(SIM.t * 0.7)).toFixed(3),
        az:     +( 0.99 + 0.01 * Math.sin(SIM.t * 1.3)).toFixed(3),
        gx:     +((Math.random()-0.5) * 1.2).toFixed(2),
        gy:     +SIM.rate.toFixed(2),
        gz:     +(SIM.mode === 'ARMED' ? Math.sin(SIM.t * 0.6) * 12 : 0.2).toFixed(2),
        roll:   +(0.3 * Math.sin(SIM.t * 0.9)).toFixed(2),
        yaw:    +(SIM.mode === 'ARMED' ? Math.sin(SIM.t * 0.6) * 12 : 0.2).toFixed(2),
        imu_dt: +(2.0 + Math.random() * 0.15).toFixed(3),
        imu:    true
      }), 'application/json');
    }

    if (u.indexOf('/api/scan') === 0) {
      return reply(JSON.stringify({ n: 1, addrs: ['0x68'] }), 'application/json');
    }

    if (u.indexOf('/api/drive') === 0) {
      var ml = u.match(/[?&]l=(-?[\d.]+)/);
      var my = u.match(/[?&]y=(-?[\d.]+)/);
      SIM.lean   = ml ? parseFloat(ml[1]) : 0;
      SIM.yaw    = my ? parseFloat(my[1]) : 0;
      SIM.lastRc = Date.now();
      return reply('', 'text/plain');
    }

    if (u.indexOf('/api/cmd') === 0) {
      var m = u.match(/c=([^&]*)/);
      return reply(exec(m ? decodeURIComponent(m[1]) : ''), 'text/plain');
    }

    return Promise.resolve(new Response('', { status: 404 }));
  };

  /* Start armed so the preview shows a live robot. */
  setTimeout(function () { SIM.mode = 'ARMED'; }, 1200);
})();
