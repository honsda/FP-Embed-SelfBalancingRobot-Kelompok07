#include "webui.h"

#include "config.h"

#if WEB_ENABLED

#include <WiFi.h>
#include <WebServer.h>

#if WEB_MDNS
#include <ESPmDNS.h>
#endif

#include "blynkcloud.h"
#include "cmd.h"
#include "control.h"
#include "dashboard_html.h"
#include "drive_html.h"
#include "imu.h"
#include "motor.h"
#include "state.h"

/* =====================================================================
 *  Dashboard transport.
 *
 *  Design choices, so they are not mysterious later:
 *
 *   * Built-in WebServer, not ESPAsyncWebServer. Zero external libraries,
 *     nothing that can break when the Arduino core moves.
 *   * The page polls /api/state at 10 Hz instead of a WebSocket. A 250 Hz
 *     control loop has no business sharing an async TCP task, and 10 Hz
 *     is far more than a human needs to read numbers.
 *   * All of it runs in loop() on core 1, priority 1.
 * ===================================================================== */

namespace {

WebServer s_server(WEB_PORT);
bool      s_up = false;
bool      s_shutdown = false;

String stateJson() {
  const DriveState d = shared::driveSnapshot();
  const ImuState   m = shared::imuSnapshot();
  float kp, ki, kd;
  control::gains(&kp, &ki, &kd);

  char b[640];
  snprintf(b, sizeof(b),
           "{\"mode\":\"%s\",\"pitch\":%.2f,\"rate\":%.1f,\"sp\":%.2f,"
           "\"out\":%.3f,\"l\":%.3f,\"r\":%.3f,"
           "\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.4f,"
           "\"kick\":%.3f,\"slew\":%.0f,\"ftau\":%.2f,"
           "\"loops\":%lu,\"faults\":%lu,\"seq\":%lu,"
           "\"jitter\":%lu,\"hz\":%.1f,\"up\":%lu,\"rc\":%s,"
           "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
           "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
           "\"roll\":%.2f,\"yaw\":%.2f,\"imu_dt\":%.3f,\"imu\":%s,"
           "\"blynk\":%s}",
           modeName(shared::mode()), m.pitch, m.pitchRate,
           control::setpoint(), d.pidOut, d.throttleL, d.throttleR,
           kp, ki, kd, motor::kick(), motor::slew(), imu::filterTau(),
           (unsigned long)d.loops, (unsigned long)d.faults,
           (unsigned long)m.seq,
           (unsigned long)control::jitterUs(), control::loopHz(),
           (unsigned long)(millis() / 1000UL),
           control::rcActive() ? "true" : "false",
           m.ax, m.ay, m.az,
           m.gx, m.gy, m.gz,
           m.roll, m.yawRate, m.dt * 1000.0f,
           m.valid ? "true" : "false",
           blynkcloud::connected() ? "true" : "false");
  return String(b);
}

void handleRoot() {
  s_server.send_P(200, "text/html", DASHBOARD_HTML);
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

  delay(100);  // let the AP finish coming up before the server starts

  s_server.on("/", handleRoot);
  s_server.on("/drive", []() { s_server.send_P(200, "text/html", DRIVE_HTML); });
  s_server.on("/api/state", handleState);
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
