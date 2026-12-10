/*
 * motor_pwm_test — DRV8833 + TT motor bench test
 *
 * Standalone tool for the FIRST power-up, with the robot propped up so the
 * wheels are off the ground. It does not include the main firmware.
 *
 * Wiring (docs/WIRING.md):
 *      DRV8833 AIN1 -> GPIO4     BIN1 -> GPIO6
 *      DRV8833 AIN2 -> GPIO5     BIN2 -> GPIO7
 *      DRV8833 STBY -> 3V3       VM   -> Buck B 6 V
 *
 * Menu (115200 baud)
 *      f / b   forward / reverse at the current duty
 *      l / r   spin left / right (differential)
 *      + / -   duty +-5 %
 *      1..9    duty = 10..90 % forward (0 = stop)
 *      w       sweep 0 -> 60 % -> 0 (checks direction and stiction)
 *      s/space STOP
 *      h / ?   help
 *
 * Safety: a 4 s dead-man timer stops both motors if no key arrives, and the
 * duty is slew-limited like the real firmware. Motors always start stopped.
 */

#include <Arduino.h>

static constexpr int   PIN_L_IN1 = 4;
static constexpr int   PIN_L_IN2 = 5;
static constexpr int   PIN_R_IN1 = 6;
static constexpr int   PIN_R_IN2 = 7;

static constexpr int   PWM_HZ    = 20000;
static constexpr int   PWM_BITS  = 10;       // 0..1023
static constexpr float DEADBAND  = 0.03f;
static constexpr float KICK      = 0.10f;
static constexpr float SLEW_PER_S = 8.0f;    // duty units per second
static constexpr uint32_t TIMEOUT_MS = 4000;

/* Flip one of these if a wheel runs the wrong way (same as config.h). */
static constexpr bool L_INVERT = false;
static constexpr bool R_INVERT = false;

static float s_duty   = 0.40f;   // requested magnitude, 0..1
static float s_outL   = 0.0f;    // ramped output, -1..1
static float s_outR   = 0.0f;
static float s_tgtL   = 0.0f;
static float s_tgtR   = 0.0f;
static uint32_t s_lastKey = 0;
static bool  s_sweep  = false;
static float s_sweepPhase = 0.0f;

/* --------------------------------------------------------------- PWM */
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmSetup(int pin) { ledcAttach(pin, PWM_HZ, PWM_BITS); }
static void pwmWrite(int pin, int duty) { ledcWrite(pin, duty); }
#else
static void pwmSetup(int pin) {
  const int ch = (pin == PIN_L_IN1) ? 0 : (pin == PIN_L_IN2) ? 1
               : (pin == PIN_R_IN1) ? 2 : 3;
  ledcSetup(ch, PWM_HZ, PWM_BITS);
  ledcAttachPin(pin, ch);
}
static void pwmWrite(int pin, int duty) {
  const int ch = (pin == PIN_L_IN1) ? 0 : (pin == PIN_L_IN2) ? 1
               : (pin == PIN_R_IN1) ? 2 : 3;
  ledcWrite(ch, duty);
}
#endif

static void sideOut(int in1, int in2, float v) {
  v = constrain(v, -1.0f, 1.0f);
  if (fabsf(v) < DEADBAND) v = 0.0f;
  if (v != 0.0f && fabsf(v) < KICK) v = (v > 0 ? KICK : -KICK);

  const int duty = (int)(fabsf(v) * ((1 << PWM_BITS) - 1));
  const bool fwd = v > 0;
  pwmWrite(in1, fwd ? duty : 0);
  pwmWrite(in2, fwd ? 0 : duty);
}

static void applyOutputs() {
  sideOut(PIN_L_IN1, PIN_L_IN2, L_INVERT ? -s_outL : s_outL);
  sideOut(PIN_R_IN1, PIN_R_IN2, R_INVERT ? -s_outR : s_outR);
}

static void stop(const char* why) {
  s_tgtL = s_tgtR = 0.0f;
  s_outL = s_outR = 0.0f;
  s_sweep = false;
  applyOutputs();
  Serial.printf("[stop] %s\n", why);
}

/* ------------------------------------------------------------- output */
static void show() {
  Serial.printf("  duty=%3.0f%%  L=%+.2f  R=%+.2f  (target L=%+.2f R=%+.2f)\n",
                s_duty * 100.0f, s_outL, s_outR, s_tgtL, s_tgtR);
}

static void setTargets(float l, float r, const char* name) {
  s_tgtL = constrain(l, -1.0f, 1.0f);
  s_tgtR = constrain(r, -1.0f, 1.0f);
  s_lastKey = millis();
  Serial.printf("[%s]\n", name);
  show();
}

static void help() {
  Serial.println();
  Serial.println("=== Tes motor DRV8833 ===");
  Serial.println("  f/b  maju/mundur      l/r  putar kiri/kanan");
  Serial.println("  +/-  duty +-5%%        1..9 duty 10..90%% (maju)");
  Serial.println("  0/s  STOP            w    sapuan 0-60-0 %%");
  Serial.println("  h/?  bantuan          batas: 4 s tanpa tombol -> STOP");
  Serial.println("Pastikan roda DIANGKAT sebelum menekan tombol.");
  Serial.println();
}

/* --------------------------------------------------------------- main */
void setup() {
  Serial.begin(115200);
  delay(400);

  pwmSetup(PIN_L_IN1);
  pwmSetup(PIN_L_IN2);
  pwmSetup(PIN_R_IN1);
  pwmSetup(PIN_R_IN2);
  stop("boot");

  s_lastKey = millis();
  Serial.println("\n=== BalanceBot · tes PWM motor ===");
  help();
}

void loop() {
  /* ---- keys ---- */
  while (Serial.available()) {
    const int c = Serial.read();
    s_lastKey = millis();
    s_sweep = false;

    switch (c) {
      case 'f': setTargets( s_duty,  s_duty, "maju"); break;
      case 'b': setTargets(-s_duty, -s_duty, "mundur"); break;
      case 'l': setTargets(-s_duty,  s_duty, "putar kiri"); break;
      case 'r': setTargets( s_duty, -s_duty, "putar kanan"); break;
      case '+': s_duty = fminf(1.0f, s_duty + 0.05f); show(); break;
      case '-': s_duty = fmaxf(0.0f, s_duty - 0.05f); show(); break;
      case 'w':
        s_sweep = true;
        s_sweepPhase = 0.0f;
        Serial.println("[sweep] 0 -> 60 % -> 0 (maju)");
        break;
      case 's': case ' ': case '0': stop("manual"); break;
      case 'h': case '?': help(); break;
      case '\r': case '\n': break;
      default:
        if (c >= '1' && c <= '9') {
          s_duty = (c - '0') / 10.0f;
          setTargets(s_duty, s_duty, "duty manual");
        }
        break;
    }
  }

  /* ---- sweep profile ---- */
  if (s_sweep) {
    s_sweepPhase += 0.02f;                       // 20 ms steps
    if (s_sweepPhase >= 6.0f) {
      stop("sweep selesai");
    } else {
      const float p = s_sweepPhase < 3.0f
                          ? s_sweepPhase
                          : 6.0f - s_sweepPhase; // 3 s up, 3 s down
      const float mag = p / 3.0f * 0.60f;
      s_tgtL = s_tgtR = mag;
      s_lastKey = millis();                      // sweep feeds its own timer
    }
  }

  /* ---- dead-man timer ---- */
  if ((s_tgtL != 0.0f || s_tgtR != 0.0f) &&
      millis() - s_lastKey > TIMEOUT_MS) {
    stop("timeout 4 s — tidak ada perintah");
  }

  /* ---- slew limit, same 8 duty/s as the firmware ---- */
  const float dt = 0.005f;                       // loop below runs at 200 Hz
  const float step = SLEW_PER_S * dt;
  s_outL += constrain(s_tgtL - s_outL, -step, step);
  s_outR += constrain(s_tgtR - s_outR, -step, step);
  applyOutputs();

  delay(5);
}
