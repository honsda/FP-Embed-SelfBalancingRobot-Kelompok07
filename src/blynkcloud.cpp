#include "blynkcloud.h"

#include "config.h"

/* =====================================================================
 *  Blynk cloud link - implementation.
 *
 *  See include/config.h ("BLYNK CLOUD") for the datastream table and the
 *  three-step setup. With BLYNK_ENABLED 0 the whole file collapses to the
 *  four stubs at the bottom of this block, so the firmware keeps building
 *  with no account, no secrets file and no Blynk library symbols.
 * ===================================================================== */

#if !BLYNK_ENABLED

namespace blynkcloud {
void begin() { Serial.println("[blynk] disabled (BLYNK_ENABLED 0)"); }
void poll() {}
bool connected() { return false; }
}  // namespace blynkcloud

#else  /* BLYNK_ENABLED */

#if __has_include("blynk_secrets.h")
#include "blynk_secrets.h"
#else
#error "BLYNK_ENABLED 1 but include/blynk_secrets.h is missing. Copy include/blynk_secrets.h.example to include/blynk_secrets.h and fill in the token."
#endif

#define BLYNK_PRINT Serial
#define BLYNK_NO_FANCY_LOGO

#include <BlynkSimpleEsp32.h>
#include <WiFi.h>

#include "control.h"
#include "state.h"

/* Virtual pins. BLYNK_WRITE() token-pastes its argument, so the handlers
 * below must spell the number literally; these names are for the rest of
 * the code and for the documentation. */
#define VP_LEAN   0   // double  lean setpoint,  -RC_MAX_LEAN_DEG .. +
#define VP_YAW    1   // double  yaw rate,       -RC_MAX_YAW_DPS  .. +
#define VP_ARM    2   // integer 0 = disarm, 1 = arm
#define VP_PITCH  3   // double  telemetry: pitch (deg)
#define VP_RATE   4   // double  telemetry: pitch rate (deg/s)
#define VP_DUTY   5   // double  telemetry: PID output / duty
#define VP_MODE   6   // string  telemetry: BOOT/ARMED/DISARMED/...

namespace {

bool     s_started   = false;
bool     s_wasConn   = false;

/* Last command from the app. Re-asserted for BLYNK_CMD_HOLD_MS so a
 * slider keeps working, then dropped: the 400 ms RC watchdog in
 * control.cpp decays the setpoint to zero on its own. A dropped cloud
 * link therefore stops the robot instead of leaving it leaning. */
float    s_lean      = 0.0f;
float    s_yaw       = 0.0f;
uint32_t s_leanMs    = 0;
uint32_t s_yawMs     = 0;
bool     s_haveLean  = false;
bool     s_haveYaw   = false;

uint32_t s_lastFeedMs = 0;
uint32_t s_lastTelMs  = 0;

}  // namespace

/* ---- app -> robot --------------------------------------------------- */

BLYNK_WRITE(0) {  // VP_LEAN
  s_lean     = constrain(param.asFloat(), -RC_MAX_LEAN_DEG, RC_MAX_LEAN_DEG);
  s_leanMs   = millis();
  s_haveLean = true;
}

BLYNK_WRITE(1) {  // VP_YAW
  s_yaw     = constrain(param.asFloat(), -RC_MAX_YAW_DPS, RC_MAX_YAW_DPS);
  s_yawMs   = millis();
  s_haveYaw = true;
}

BLYNK_WRITE(2) {  // VP_ARM
  const bool arm = param.asInt() != 0;
  shared::requestArm(arm);
  Serial.printf("[blynk] %s request\n", arm ? "ARM" : "DISARM");
}

/* ---- robot -> app --------------------------------------------------- */

namespace blynkcloud {

void begin() {
  /* AP+STA: the dashboard soft AP from webui::begin() keeps its address,
   * and the station interface joins the router for Blynk at the same time.
   * WiFi.mode() is a no-op if webui already selected AP_STA. */
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);        // power save adds 100-300 ms of jitter
  WiFi.setAutoReconnect(true);
  WiFi.begin(BLYNK_WIFI_SSID, BLYNK_WIFI_PASS);

  Serial.printf("[blynk] joining \"%s\" (2.4 GHz only)\n", BLYNK_WIFI_SSID);

  Blynk.config(BLYNK_AUTH_TOKEN);
  Blynk.run();                 // kick the first (non-blocking) attempt

  s_started = true;
  Serial.println("[blynk] link is asynchronous; boot continues");
}

void poll() {
  if (!s_started) return;

  Blynk.run();

  const uint32_t now  = millis();
  const bool     conn = Blynk.connected();

  if (conn != s_wasConn) {
    s_wasConn = conn;
    if (conn) {
      Serial.printf("[blynk] connected as %s\n",
                    WiFi.localIP().toString().c_str());
      /* Push the real arm state to the switch widget. We never call
       * syncVirtual(V0/V1/V2): that would replay the last value stored in
       * the cloud and could arm the robot on boot. */
      Blynk.virtualWrite(VP_ARM,
                         shared::mode() == BotMode::ARMED ? 1 : 0);
      s_lastTelMs = 0;
    } else {
      Serial.println("[blynk] link down - RC decays in 400 ms");
      if (Blynk.isTokenInvalid()) {
        Serial.println("[blynk] auth token rejected; check blynk_secrets.h");
      }
    }
  }

  if (!conn) return;

  /* Keep the RC watchdog fed only while the command is fresh. */
  const bool leanFresh = s_haveLean && (now - s_leanMs) < BLYNK_CMD_HOLD_MS;
  const bool yawFresh  = s_haveYaw  && (now - s_yawMs)  < BLYNK_CMD_HOLD_MS;

  if ((leanFresh || yawFresh) && (now - s_lastFeedMs) >= 40) {
    s_lastFeedMs = now;
    control::setDrive(leanFresh ? s_lean : 0.0f,
                      yawFresh  ? s_yaw  : 0.0f);
  }

  /* 2 Hz telemetry on four pins = 8 writes/s, below BLYNK_MSG_LIMIT (15). */
  if (now - s_lastTelMs >= BLYNK_TELEMETRY_MS) {
    s_lastTelMs = now;
    const ImuState   m = shared::imuSnapshot();
    const DriveState d = shared::driveSnapshot();
    Blynk.virtualWrite(VP_PITCH, m.pitch);
    Blynk.virtualWrite(VP_RATE,  m.pitchRate);
    Blynk.virtualWrite(VP_DUTY,  d.pidOut);
    Blynk.virtualWrite(VP_MODE,  modeName(shared::mode()));
  }
}

bool connected() { return s_started && Blynk.connected(); }

}  // namespace blynkcloud

#endif  /* BLYNK_ENABLED */
