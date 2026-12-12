#include "webui.h"

#include "config.h"

#if WEB_ENABLED

#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>

#if WEB_MDNS
#include <ESPmDNS.h>
#endif

#include "blynkcloud.h"
#include "cmd.h"
#include "control.h"
#include "dashboard_html.h"
#include "drive_html.h"
#include "flightlog.h"
#include "imu.h"
#include "motor.h"
#include "state.h"

/* Dashboard transport: built-in WebServer, no external library, all in
 * loop() at priority 1. The page polls /api/state at 4 Hz with one request
 * in flight; a failure backs off to 1 s. */

namespace {

WebServer s_server(WEB_PORT);
bool      s_up = false;
bool      s_shutdown = false;

String stateJson() {
  const DriveState d = shared::driveSnapshot();
  const ImuState   m = shared::imuSnapshot();
  float kp, ki, kd;
  control::gains(&kp, &ki, &kd);
  float tp, ti, td;
  control::pidTerms(&tp, &ti, &td);
  float tkp = 0.0f, tmax = 0.0f;
  control::turn(&tkp, &tmax);

  char b[896];
  snprintf(b, sizeof(b),
           "{\"mode\":\"%s\",\"pitch\":%.2f,\"acc\":%.2f,\"rate\":%.1f,\"sp\":%.2f,"
           "\"out\":%.3f,\"l\":%.3f,\"r\":%.3f,"
           "\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.4f,"
           "\"p_term\":%.3f,\"i_term\":%.3f,\"d_term\":%.3f,"
           "\"i_limit\":%.3f,"
           "\"d_lpf\":%.1f,"
           "\"kick\":%.3f,\"slew\":%.0f,\"ftau\":%.2f,"
           "\"loops\":%lu,\"faults\":%lu,\"seq\":%lu,"
           "\"jitter\":%lu,\"hz\":%.1f,\"up\":%lu,\"rc\":%s,"
           "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
           "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
           "\"roll\":%.2f,\"yaw\":%.2f,\"imu_dt\":%.3f,\"imu\":%s,"
           "\"yaw_sign\":%.0f,\"turn_kp\":%.4f,\"turn_max\":%.2f,"
           "\"turn\":%.3f,"
           "\"gyro_bias\":%.2f,\"sign\":%.0f,\"mount\":%.2f,"
           "\"blynk\":%s}",
           modeName(shared::mode()), m.pitch, m.accPitch, m.pitchRate,
           control::setpoint(), d.pidOut, d.throttleL, d.throttleR,
           kp, ki, kd, tp, ti, td, (double)control::iLimit(),
           (double)control::dLpfHz(),
           motor::kick(), motor::slew(), imu::filterTau(),
           (unsigned long)d.loops, (unsigned long)d.faults,
           (unsigned long)m.seq,
           (unsigned long)control::jitterUs(), control::loopHz(),
           (unsigned long)(millis() / 1000UL),
           control::rcActive() ? "true" : "false",
           m.ax, m.ay, m.az,
           m.gx, m.gy, m.gz,
           m.roll, m.yawRate, m.dt * 1000.0f,
           m.valid ? "true" : "false",
           (double)control::yawSign(), (double)tkp, (double)tmax,
           d.turn,
           imu::gyroBiasDps(), imu::pitchSign(), imu::pitchOffset(),
           blynkcloud::connected() ? "true" : "false");
  return String(b);
}

void handleRoot() {
  s_server.send_P(200, "text/html", DASHBOARD_HTML);
}

/* Serve the flight recorder as a CSV download. The robot runs on battery, so
 * this avoids a serial dump. Only meaningful while DISARMED; ?erase=1 clears
 * the file after sending. */
void handleLog() {
  File f = LittleFS.open(flightlog::path(), "r");
  if (!f) {
    s_server.send(404, "text/plain", "no trace on flash\n");
    return;
  }
  const bool erase = s_server.hasArg("erase");
  s_server.sendHeader("Cache-Control", "no-store");
  s_server.sendHeader("Content-Disposition",
                      "attachment; filename=\"trace.csv\"");
  s_server.streamFile(f, "text/csv");
  f.close();
  if (erase) flightlog::erase();
}

void handleState() {
  s_server.sendHeader("Cache-Control", "no-store");
  s_server.send(200, "application/json", stateJson());
}

void handleCmd() {
  if (!s_server.hasArg("c")) {
    s_server.send(400, "text/plain", "missing ?c=\n");
    return;
  }
  String reply = cmd::execute(s_server.arg("c").c_str());
  if (reply.isEmpty()) reply = "unknown command\n";
  s_server.send(200, "text/plain", reply);
}

void handleDrive() {
  s_server.sendHeader("Cache-Control", "no-store");
  const float lean = s_server.hasArg("l") ? s_server.arg("l").toFloat() : 0.0f;
  const float yaw  = s_server.hasArg("y") ? s_server.arg("y").toFloat() : 0.0f;
  control::setDrive(lean, yaw);
  s_server.send(200, "text/plain", "");
}

/* On-demand I2C scan. Refuses while the sampler owns the bus: Wire is not
 * thread-safe, so scanning mid-run could corrupt a sample. */
void handleScan() {
  const ImuState m = shared::imuSnapshot();
  if (m.valid || shared::mode() == BotMode::CALIBRATING) {
    s_server.send(200, "application/json", "{\"busy\":true}");
    return;
  }

  uint8_t found[8];
  const int n = imu::scan(found, 8);

  char b[160];
  int p = snprintf(b, sizeof(b), "{\"n\":%d,\"addrs\":[", n);
  for (int i = 0; i < n && i < 8 && p < (int)sizeof(b) - 10; i++) {
    p += snprintf(b + p, sizeof(b) - p, "%s\"0x%02X\"", i ? "," : "", found[i]);
  }
  snprintf(b + p, sizeof(b) - p, "]}");
  s_server.send(200, "application/json", b);
}

void handleNotFound() {
  s_server.send(404, "text/plain", "not found\n");
}

}  // namespace

namespace webui {

void begin() {
  WiFi.persistent(false);

#if BLYNK_ENABLED
  /* AP+STA: the dashboard AP stays up on 192.168.4.1 and the station
   * interface is free for blynkcloud::begin() to join the router. */
  WiFi.mode(WIFI_AP_STA);
#else
  WiFi.mode(WIFI_AP);
#endif

  if (!WiFi.softAP(WIFI_SSID, WIFI_PASS)) {
    Serial.println("[web] softAP failed - dashboard unavailable");
    return;
  }

  /* Modem sleep parks the radio between beacons and drops the client's
   * first SYN, turning a 56 ms page load into ~1 s and eventually a
   * connection reset. It saves battery, but the radio is not the budget
   * here. */
  WiFi.setSleep(false);

  delay(100);  // let the AP finish coming up before the server starts

  s_server.on("/", handleRoot);
  s_server.on("/drive", []() { s_server.send_P(200, "text/html", DRIVE_HTML); });
  s_server.on("/api/state", handleState);
  s_server.on("/api/log", handleLog);
  s_server.on("/api/drive", handleDrive);
  s_server.on("/api/scan", handleScan);
  s_server.on("/api/cmd", handleCmd);
  s_server.on("/favicon.ico", []() { s_server.send(204); });
  s_server.onNotFound(handleNotFound);
  s_server.begin();

  s_up = true;

  Serial.printf("[web] AP \"%s\" pass \"%s\"\n", WIFI_SSID, WIFI_PASS);
  Serial.printf("[web] open http://%s/\n", WiFi.softAPIP().toString().c_str());

#if WEB_MDNS
  if (MDNS.begin(WEB_MDNS_HOST)) {
    MDNS.addService("http", "tcp", WEB_PORT);
    Serial.printf("[web] or http://%s.local/\n", WEB_MDNS_HOST);
  }
#endif
}

void poll() {
  if (!s_up) return;

  s_server.handleClient();

  if (s_shutdown) {
    s_shutdown = false;
    s_up = false;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    Serial.println("[web] radio off");
  }
}

void requestShutdown() { s_shutdown = true; }

bool running() { return s_up; }

String ip() { return s_up ? WiFi.softAPIP().toString() : String("0.0.0.0"); }

}  // namespace webui

#else  /* WEB_ENABLED == 0 */

namespace webui {
void   begin() { Serial.println("[web] disabled at build time"); }
void   poll() {}
bool   running() { return false; }
String ip() { return String("0.0.0.0"); }
void   requestShutdown() {}
}  // namespace webui

#endif
