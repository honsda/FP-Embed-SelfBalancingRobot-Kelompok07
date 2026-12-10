#include "cmd.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "control.h"
#include "imu.h"
#include "state.h"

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
      "  v      toggle the serial plot stream\n"
      "  x      turn Wi-Fi off (dashboard link dies, robot keeps running)\n"
      "  ?      this help\n"
      "\n");
}

String status() {
  const DriveState d = shared::driveSnapshot();
  const ImuState   m = shared::imuSnapshot();
  float kp, ki, kd;
  control::gains(&kp, &ki, &kd);

  char a[192], b[192];
  snprintf(a, sizeof(a),
           "# mode=%s  pitch=%+.2f  rate=%+.1f  sp=%+.2f  "
           "out=%+.3f  L=%+.3f R=%+.3f\n",
           modeName(shared::mode()), m.pitch, m.pitchRate,
           control::setpoint(), d.pidOut, d.throttleL, d.throttleR);
  snprintf(b, sizeof(b),
           "# kp=%.3f ki=%.3f kd=%.4f  loops=%lu faults=%lu  "
           "imu_seq=%lu  jitter=%lu us  hz=%.1f\n",
           kp, ki, kd, (unsigned long)d.loops, (unsigned long)d.faults,
           (unsigned long)m.seq, (unsigned long)control::jitterUs(),
           control::loopHz());
  return String(a) + b;
}

String execute(const char* line) {
  if (!line || !*line) return String();

  char s[48];
  size_t n = strnlen(line, sizeof(s) - 1);
  memcpy(s, line, n);
  s[n] = '\0';

  switch (tolower((unsigned char)s[0])) {
    case 'a':
      shared::requestArm(true);
      return String("arm requested\n");

    case 'd':
      shared::requestArm(false);
      return String("disarm requested\n");

    case 'z':
      shared::requestZeroSetpoint();
      return String("zeroing setpoint\n");

    case 't': {
      const float v = argFloat(s);
      control::setSetpoint(v);
      return String("target = ") + String(v, 2) + " deg\n";
    }

    case 'c':
      imu::requestCalibration();
      return String("calibrating gyro - hold still\n");

    case 's':
      return status();

    case 'v':
      s_stream = !s_stream;
      return String("plot stream ") + (s_stream ? "on\n" : "off\n");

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
      const float v = argFloat(s);
      float kp, ki, kd;
      control::gains(&kp, &ki, &kd);
      if (s[0] == 'p') kp = v;
      if (s[0] == 'i') ki = v;
      if (s[0] == 'k') kd = v;
      control::tune(kp, ki, kd);
      char b[64];
      snprintf(b, sizeof(b), "gains kp=%.3f ki=%.3f kd=%.4f\n", kp, ki, kd);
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
