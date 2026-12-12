#include "cmd.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "control.h"
#include "flightlog.h"
#include "imu.h"
#include "motor.h"
#include "persist.h"
#include "pid.h"
#include "state.h"
#include "telemetry.h"

#if WEB_ENABLED
#include <WiFi.h>
#include "webui.h"
#endif

namespace {

bool s_stream = true;

/* Parses the argument that follows the single command letter.
 * Accepts "p0.35", "p 0.35" and "p=0.35". */
float argFloat(const char* s) {
  const char* p = s + 1;
  while (*p == ' ' || *p == '=' || *p == ':') p++;
  return atof(p);
}

/* True when the command actually carries an argument. atof("") is 0.0, so
 * without this a bare 'p' would set Kp to zero and a bare 'f' would drop
 * the filter tau to its 0.05 s floor - both silent, both fatal while the
 * robot is balancing. Bare commands are treated as queries instead. */
bool argPresent(const char* s) {
  const char* p = s + 1;
  while (*p == ' ' || *p == '=' || *p == ':') p++;
  return *p != '\0';
}

}  // namespace

namespace cmd {

String help() {
  return String(
      "\n"
      "  a      arm\n"
      "  d      disarm\n"
      "  z      zero setpoint (current lean becomes upright)\n"
      "  t<v>   set target pitch in degrees, e.g. t1.5\n"
      "  c      calibrate gyro (hold still)\n"
      "  s      status\n"
      "  m<v>   motor test, both wheels v duty for 3 s (e.g. m0.3)\n"
      "  p<v>   set Kp    i<v>  set Ki    k<v>  set Kd\n"
      "  j<v>   set motor kick duty (stiction)  w<v>  set slew/s\n"
      "  f<v>   set accelerometer filter tau in seconds (default 0.35)\n"
      "  n<v>   set integral clamp (default 0.05; 0.15-0.25 gives it teeth)\n"
      "  q<v>   set D-term low-pass, Hz (default 44; lower = laggier, laziness)\n"
      "  o<v>   set IMU mount offset, deg (normally measured by `z`)\n"
      "  y      show the loop direction; y! flips it (robot drives away from\n"
      "         the fall? flip this - then `z` again)\n"
      "  Y      show yaw sign / damping; Y! flips the gyro sign (disarmed)\n"
      "  g<v>   set yaw damping gain (default 0.0018)\n"
      "  G<v>   set yaw differential clamp (default 0.25 duty)\n"
      "  S      save trim + gains to flash (survives power-off)\n"
      "  !      forget saved settings (reboot for config.h defaults)\n"
      "  v      toggle the serial plot stream\n"
      "  r      toggle the raw accel/gyro line (mounting check)\n"
      "  l      dump the on-board flight recorder; l0 erases it\n"
      "  x      turn Wi-Fi off (dashboard link dies, robot keeps running)\n"
      "  ?      this help\n"
      "\n");
}

String status() {
  const DriveState d = shared::driveSnapshot();
  const ImuState   m = shared::imuSnapshot();
  float kp, ki, kd;
  control::gains(&kp, &ki, &kd);
  float tp, ti, td;
  control::pidTerms(&tp, &ti, &td);

  char a[248], b[208], c[224], e[128];
  snprintf(a, sizeof(a),
           "# mode=%s  pitch=%+.2f  rate=%+.1f  roll=%+.1f  sp=%+.2f  "
           "out=%+.3f  L=%+.3f R=%+.3f  bias_y=%+.2f  sign=%+.0f\n",
           modeName(shared::mode()), m.pitch, m.pitchRate, m.roll,
           control::setpoint(), d.pidOut, d.throttleL, d.throttleR,
           imu::gyroBiasDps(), imu::pitchSign());
  snprintf(b, sizeof(b),
           "# kp=%.3f ki=%.3f kd=%.4f  kick=%.3f slew=%.0f  loops=%lu faults=%lu  "
           "imu_seq=%lu  jitter=%lu us  hz=%.1f\n",
           kp, ki, kd, motor::kick(), motor::slew(),
           (unsigned long)d.loops, (unsigned long)d.faults,
           (unsigned long)m.seq, (unsigned long)control::jitterUs(),
           control::loopHz());
  /* Split the output so a tuning run can see WHICH term is doing the work:
   * a saturating `i` means the robot is holding a lean, not a gain problem.
   * `bias_y` is the balance-axis gyro bias in dps; lean_from_bias below is
   * what it costs you, bias * IMU_LPF_TAU_S, and should sit near 0 once the
   * zero-rate update has converged. */
  snprintf(c, sizeof(c),
           "# terms  p=%+.3f i=%+.3f d=%+.3f  i_limit=%.3f  d_lpf=%.0f Hz  "
           "mount=%+.2f deg  lean_from_bias=%+.2f deg\n",
           tp, ti, td, (double)control::iLimit(), (double)control::dLpfHz(),
           (double)imu::pitchOffset(),
           imu::gyroBiasDps() * imu::filterTau());
  float tkp = 0.0f, tmax = 0.0f;
  control::turn(&tkp, &tmax);
  snprintf(e, sizeof(e),
           "# yaw  sign=%+.0f  kp=%.4f  clamp=%.2f  meas=%+.0f dps -> turn=%+.3f\n",
           (double)control::yawSign(), (double)tkp, (double)tmax,
           (double)m.yawRate,
           (double)clampf(control::yawSign() * m.yawRate * tkp, -tmax, tmax));
  return String(a) + b + c + e;
}

String execute(const char* line) {
  if (!line || !*line) return String();

  char s[48];
  size_t n = strnlen(line, sizeof(s) - 1);
  memcpy(s, line, n);
  s[n] = '\0';

  /* Uppercase commands are deliberately distinct from their lowercase
   * counterparts, so they are dispatched BEFORE the switch below
   * lowercases the letter: `S` must not become `s` (status) and `R` must
   * not become `r`. Both are operator actions with consequences, so a
   * bare lowercase letter must never trigger them. */
  if (s[0] == 'S') {
    /* Explicit save. Gains are NOT auto-saved on every p/i/k: the
     * auto-tuner rewrites all seven knobs before each trial, so that would
     * be ~150 flash commits in four minutes for values that are mostly
     * about to be discarded. `z` and `t` do save, because a trim is
     * something the operator expects to still be true tomorrow. */
    if (!persist::save()) return String("save FAILED\n");
    float kp, ki, kd;
    control::gains(&kp, &ki, &kd);
    char b[128];
    snprintf(b, sizeof(b),
             "saved: trim=%+.2f kp=%.3f ki=%.3f kd=%.4f kick=%.3f "
             "slew=%.1f tau=%.2f sign=%+.0f\n",
             control::setpoint(), kp, ki, kd, motor::kick(),
             motor::slew(), imu::filterTau(), imu::pitchSign());
    return String(b);
  }

  /* Erase is '!' rather than 'R' on purpose: lowercase 'r' already toggles
   * the raw accel dump, so a capital R would be one Shift key away from
   * wiping the operator's calibration when they meant a diagnostic. */
  if (s[0] == '!') {
    persist::clear();
    return String("saved settings erased - reboot for config.h defaults\n");
  }

  /* Yaw sign. Uppercase so it cannot be confused with `y` (balance-loop
   * direction). Deliberately disarmed-only: a differential command that
   * reverses while the wheels are driving is an instant spin. */
  if (s[0] == 'Y') {
    float want = 0.0f;
    if (s[1] == '!') {
      want = -control::yawSign();
    } else if (argPresent(s)) {
      want = argFloat(s);
    } else {
      float tkp = 0.0f, tmax = 0.0f;
      control::turn(&tkp, &tmax);
      char q[160];
      snprintf(q, sizeof(q),
               "yaw sign = %+.0f  kp=%.4f  clamp=%.2f  (flip with `Y!` if a "
               "hand twist is assisted instead of resisted)\n",
               (double)control::yawSign(), (double)tkp, (double)tmax);
      return String(q);
    }
    if (shared::mode() != BotMode::DISARMED) {
      return String("refused: disarm first - flipping yaw feedback while "
                    "armed would spin the robot\n");
    }
    control::setYawSign(want);
    char b[160];
    snprintf(b, sizeof(b),
             "yaw sign = %+.0f  (runtime only - set IMU_YAW_SIGN in config.h "
             "once the hand-twist test is right)\n",
             (double)control::yawSign());
    return String(b);
  }

  /* Yaw differential clamp. Safe to change while armed. */
  if (s[0] == 'G') {
    float tkp = 0.0f, tmax = 0.0f;
    control::turn(&tkp, &tmax);
    if (argPresent(s)) control::setTurn(-1.0f, argFloat(s));
    control::turn(&tkp, &tmax);
    char b[96];
    snprintf(b, sizeof(b), "yaw clamp = %.2f duty  (kp=%.4f)\n",
             (double)tmax, (double)tkp);
    return String(b);
  }

  switch (tolower((unsigned char)s[0])) {
    case 'a': {
      /* Same reasoning as `z`: the control task owns the decision, but the
       * dashboard only ever sees this HTTP reply, so report the gate it will
       * apply. "arm requested" with no reason is why a refused ARM looked
       * like a dead button. */
      shared::requestArm(true);
      const ImuState m = shared::imuSnapshot();
      float hp = 0.0f, ha = 0.0f, hs = 0.0f, ht = 0.0f, ham = 0.0f;
      const char* why = "";
      const bool ok = control::holdWindow(&hp, &ha, &hs, &ht, &ham, &why);
      const float tilt = fabsf(hp - control::setpoint());
      char b[224];
      if (!m.valid) {
        snprintf(b, sizeof(b),
                 "arm requested, but no IMU sample yet - refused\n");
      } else if (!ok) {
        snprintf(b, sizeof(b),
                 "arm REFUSED: %s (angle spread %.1f deg, moved %+.1f deg "
                 "over the last 2 s) - hold it still and retry\n",
                 why, hs, ht);
      } else if (!control::amagOk(ham, false)) {
        snprintf(b, sizeof(b),
                 "arm REFUSED: something is pushing it (|a| = %.2f g, want "
                 "1.00) - hold the body in the air, do not brace it against "
                 "anything\n",
                 ham);
      } else if (tilt >= ARM_TILT_DEG && imu::pitchOffset() == 0.0f) {
        /* First boot after a fresh flash: nothing has measured the IMU mount
         * yet, so "upright" does not read 0 and the tilt test is meaningless.
         * Saying "stand it upright" here would be actively misleading - it IS
         * upright. */
        snprintf(b, sizeof(b),
                 "arm REFUSED: the mount offset has not been measured yet "
                 "(pitch %+.1f deg upright) - hold it upright and send `z` "
                 "first, then `a`\n",
                 hp);
      } else if (tilt >= ARM_TILT_DEG) {
        snprintf(b, sizeof(b),
                 "arm REFUSED: pitch %+.1f deg vs sp %+.1f (%.1f apart, limit "
                 "%.0f) - stand it upright\n",
                 hp, control::setpoint(), tilt, ARM_TILT_DEG);
      } else {
        snprintf(b, sizeof(b),
                 "arming: mean pitch %+.1f, sp %+.1f, spread %.1f deg - let go\n",
                 hp, control::setpoint(), hs);
      }
      return String(b);
    }

    case 'd':
      shared::requestArm(false);
      return String("disarmed - auto-arm is cancelled until the next power "
                    "cycle\n");

    case 'z': {
      /* The decision is made by the control task (it owns the trim), but the
       * answer has to come back on this HTTP response: logq goes to the
       * serial console, and the dashboard would otherwise show nothing at
       * all. holdWindow() applies exactly the same gate the control task
       * will apply - and that gate looks at the last ~2 s, not at this
       * instant, because hand tremor alone is 8-20 dps. */
      float pitch = 0.0f, acc = 0.0f, spread = 0.0f, trend = 0.0f, amag = 0.0f;
      const char* why = "";
      const bool ok = control::holdWindow(&pitch, &acc, &spread, &trend, &amag,
                                          &why);
      shared::requestZeroSetpoint();
      char b[224];
      if (!ok) {
        snprintf(b, sizeof(b),
                 "zero REFUSED: %s (angle spread %.1f deg, drifted %+.1f deg "
                 "over the last 2 s) - hold it still and retry\n",
                 why, spread, trend);
      } else if (!control::amagOk(amag, true)) {
        snprintf(b, sizeof(b),
                 "zero REFUSED: something is pushing it (|a| = %.2f g, want "
                 "1.00) - hold the body in the air, do not brace it against "
                 "anything\n",
                 amag);
      } else {
        snprintf(b, sizeof(b),
                 "zero: mount offset now %+.2f deg, trim 0.00 "
                 "(accel %+.2f, fused %+.2f, spread %.1f deg, |a| %.2f g)\n",
                 imu::pitchOffset() + acc, acc, pitch, spread, amag);
        /* Persist it, so the trim survives the next power cycle. Deferred
         * because the control task has not applied s_trim yet. */
        persist::requestSave();
      }
      return String(b);
    }

    case 't': {
      if (argPresent(s)) {
        control::setSetpoint(argFloat(s));
        persist::requestSave();
      }
      return String("target = ") + String(control::setpoint(), 2) + " deg\n";
    }

    case 'c':
      imu::requestCalibration();
      return String("calibrating gyro - hold still\n");

    case 's':
      return status();

    case 'v':
      s_stream = !s_stream;
      return String("plot stream ") + (s_stream ? "on\n" : "off\n");

    case 'r':
      telemetry::setRaw(!telemetry::rawOn());
      return String("raw line ") + (telemetry::rawOn() ? "on\n" : "off\n");

    case 'l': {
      if (s[1] != '\0') {          // "l0" erases
        flightlog::erase();
        return String("flight log erased\n");
      }
      /* Keep the 25 Hz plot stream out of the dump, otherwise the file
       * arrives interleaved with live lines and is unreadable. */
      const bool wasStreaming = s_stream;
      s_stream = false;
      delay(60);
      Serial.printf("\n# recorder: %lu bytes at %s\n",
                    (unsigned long)flightlog::size(), flightlog::path());
      if (!flightlog::dump(Serial)) Serial.println("# recording is empty");
      s_stream = wasStreaming;
      return String("\n");
    }

    case 'm': {
      const float v = argFloat(s);
      control::testMotors(v);
      char b[64];
      snprintf(b, sizeof(b), "motor test %+.2f (3 s); 'm' alone stops\n", v);
      return String(b);
    }

    case 'p':
    case 'i':
    case 'k': {
      float kp, ki, kd;
      control::gains(&kp, &ki, &kd);
      if (argPresent(s)) {
        const float v = argFloat(s);
        if (s[0] == 'p') kp = v;
        if (s[0] == 'i') ki = v;
        if (s[0] == 'k') kd = v;
        control::tune(kp, ki, kd);
      }
      char b[64];
      snprintf(b, sizeof(b), "gains kp=%.3f ki=%.3f kd=%.4f\n", kp, ki, kd);
      return String(b);
    }

    case 'j': {
      if (argPresent(s)) motor::setKick(argFloat(s));
      char b[48];
      snprintf(b, sizeof(b), "kick = %.3f duty\n", motor::kick());
      return String(b);
    }

    case 'g': {
      float tkp = 0.0f, tmax = 0.0f;
      control::turn(&tkp, &tmax);
      if (argPresent(s)) control::setTurn(argFloat(s), -1.0f);
      control::turn(&tkp, &tmax);
      char b[80];
      snprintf(b, sizeof(b), "yaw kp = %.4f  clamp = %.2f duty\n",
               (double)tkp, (double)tmax);
      return String(b);
    }

    case 'w': {
      if (argPresent(s)) motor::setSlew(argFloat(s));
      char b[48];
      snprintf(b, sizeof(b), "slew = %.1f duty/s\n", motor::slew());
      return String(b);
    }

    case 'f': {
      if (argPresent(s)) imu::setFilterTau(argFloat(s));
      char b[48];
      snprintf(b, sizeof(b), "filter tau = %.2f s\n", imu::filterTau());
      return String(b);
    }

    case 'n': {
      if (argPresent(s)) control::setILimit(argFloat(s));
      char b[48];
      snprintf(b, sizeof(b), "i_limit = %.3f\n", (double)control::iLimit());
      return String(b);
    }

    /* D-term low-pass cutoff, Hz. 0 disables the filter entirely.
     * This is the single most phase-critical knob in the loop: every Hz you
     * remove from it is lag added straight to the derivative feedback, and a
     * balance loop is a phase-margin argument. Raise it if the robot feels
     * lazy or oscillates slowly; lower it only if the wheels buzz. */
    case 'q': {
      if (argPresent(s)) control::setDLpfHz(argFloat(s));
      char b[64];
      snprintf(b, sizeof(b), "d_lpf = %.1f Hz\n", (double)control::dLpfHz());
      return String(b);
    }

    /* IMU mounting tilt in published-pitch degrees. `o` queries, `o<deg>`
     * sets. Normally you never touch this: `z` measures it for you. It is
     * exposed so a wrong zero can be corrected without guessing. */
    case 'o': {
      if (argPresent(s)) {
        imu::setPitchOffset(argFloat(s));
        persist::requestSave();
      }
      char b[64];
      snprintf(b, sizeof(b), "mount offset = %+.2f deg\n",
               (double)imu::pitchOffset());
      return String(b);
    }

    case 'y': {
      /* Loop direction. `y` queries, `y!` flips, `y-1` / `y+1` set it.
       *
       * This is the one knob that fixes "it drives away from the fall and
       * keeps accelerating". Positive duty must drive the robot forward and
       * a forward lean must read positive pitch; if the product is negative
       * the loop is positive feedback and no gain helps. Whether chip +X
       * points forward is a mounting fact no code can derive, so the value
       * ships as a switch rather than a compile-time constant. */
      float want = 0.0f;
      if (s[1] == '!') {
        want = -imu::pitchSign();
      } else if (argPresent(s)) {
        want = argFloat(s);
      } else {
        char q[96];
        snprintf(q, sizeof(q),
                 "pitch sign = %+.0f  (flip with `y!` if the robot drives "
                 "away from the fall)\n",
                 imu::pitchSign());
        return String(q);
      }
      if (shared::mode() != BotMode::DISARMED) {
        return String("refused: disarm first - flipping the loop direction "
                      "while armed would slam the wheels\n");
      }
      imu::setPitchSign(want);
      /* The trim was latched against the old sign, so it now commands a lean
       * in the wrong direction. Zero it rather than silently inverting it. */
      control::setSetpoint(0.0f);
      char b[128];
      snprintf(b, sizeof(b),
               "pitch sign = %+.0f  (trim reset - press `z` again, then `a`)\n",
               imu::pitchSign());
      return String(b);
    }

    case 'x':
#if WEB_ENABLED
      /* Deferred: shutting the radio down from inside the request handler
       * would race with the reply being written to this very socket. */
      webui::requestShutdown();
      return String("wifi shutting down - power cycle to restore\n");
#else
      return String("wifi is not enabled in this build\n");
#endif

    case '?':
      return help();

    default:
      return String();
  }
}

bool streamOn() { return s_stream; }
void toggleStream() { s_stream = !s_stream; }

}  // namespace cmd
