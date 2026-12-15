#include <RH_ASK.h>
#include <SPI.h>

// ================== SETTINGS (PROPS OFF while testing) ==================
// Motors (us)
const int MOTOR_ARM    = 1000;  // motors off / arming signal
const int MOTOR_IDLE   = 1250;  // lowest running value (throttle stick at the bottom)
const int MOTOR_MAX    = 1400;  // value at full throttle stick
const int MOTOR_FLOOR  = 1150;  // no motor goes below this while running
const int MIX_STRENGTH = 80;    // pitch/roll/yaw test mixer strength (us at full stick)

// Smoothing (throttle units: full stick range = 1000 units)
const float THR_RISE  = 300.0f; // max rise per second
const float THR_FALL  = 600.0f; // max fall per second
const float STICK_TAU = 0.15f;  // pitch/roll/yaw low-pass time constant (seconds)

// Link loss behaviour
const unsigned long SIGNAL_TIMEOUT_MS = 500;   // no packet for this long = link lost
const float FAILSAFE_FALL   = 60.0f;           // slow descent rate while the link is lost (units/s)
const float RECONNECT_RISE  = 100.0f;          // rise rate after the link comes back (units/s)
const unsigned long LANDED_STOP_MS = 2000;     // motors stop this long after reaching idle
// ========================================================================

const int MOTOR_PINS[4] = {14, 27, 26, 25};   // M1, M2, M3, M4
// Layout: M1 front-left, M3 front-right, M4 rear-left, M2 rear-right

RH_ASK rf_driver(2000, 5, 32, 33);   // speed, RX pin (GPIO 5), unused TX, unused PTT

struct DroneData {
  int16_t throttle;
  int16_t yaw;
  int16_t pitch;
  int16_t roll;
};

DroneData rx;
unsigned long lastPacketMs = 0, packetCount = 0;
unsigned long lastPrintMs = 0, lastTickMs = 0, idleSinceMs = 0;
bool enabled = false;      // motors enabled (throttle stick must be seen LOW first)
bool wasLost = false;      // link was lost and has not come back yet
bool recovering = false;   // link just came back, throttle is ramping to the stick
float thrS = 1000, rollS = 0, pitchS = 0, yawS = 0;   // smoothed values
int out[4] = {MOTOR_ARM, MOTOR_ARM, MOTOR_ARM, MOTOR_ARM};
const char* state = "WAITING";
const int LED_PIN = 2;

// One ESC pulse per motor, each with its own width (software pulses: no PWM hardware)
void sendPulses(const int us[4]) {
  int w[4];
  bool high[4] = {true, true, true, true};
  int remaining = 4;
  for (int i = 0; i < 4; i++) w[i] = constrain(us[i], 1000, 2000);
  for (int i = 0; i < 4; i++) digitalWrite(MOTOR_PINS[i], HIGH);
  unsigned long t = micros();
  while (remaining > 0) {
    unsigned long e = micros() - t;
    for (int i = 0; i < 4; i++) {
      if (high[i] && e >= (unsigned long)w[i]) {
        digitalWrite(MOTOR_PINS[i], LOW);
        high[i] = false;
        remaining--;
      }
    }
  }
}

float stickNorm(int v) {   // 1000..2000 -> -1..+1 with a small dead zone
  float s = (constrain(v, 1000, 2000) - 1500) / 500.0f;
  return (fabsf(s) < 0.04f) ? 0.0f : s;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  if (!rf_driver.init()) Serial.println("RF receiver init FAILED");
  else Serial.println("RF receiver ready. Waiting for packets...");

  Serial.println("Arming ESCs (4 seconds)...");
  unsigned long t0 = millis();
  while (millis() - t0 < 4000) {
    sendPulses(out);
    delay(20);
  }
  Serial.println("ESCs armed. Put the throttle stick DOWN to enable the motors.");
  lastTickMs = millis();
}

void loop() {
  // --- Receive (every pass, no long delays) ---
  uint8_t buf[RH_ASK_MAX_MESSAGE_LEN];
  uint8_t buflen = sizeof(buf);
  if (rf_driver.recv(buf, &buflen)) {
    if (buflen == sizeof(DroneData)) {
      memcpy(&rx, buf, sizeof(DroneData));
      lastPacketMs = millis();
      packetCount++;
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      if (!enabled && rx.throttle < 1050) {
        enabled = true;
        idleSinceMs = 0;
        Serial.println(">>> MOTORS ENABLED <<<");
      }
    }
  }

  // --- Control tick every 20 ms (50 Hz) ---
  unsigned long now = millis();
  if (now - lastTickMs < 20) return;
  float dt = (now - lastTickMs) / 1000.0f;
  lastTickMs = now;
  if (dt > 0.1f) dt = 0.1f;

  bool signalOk = (packetCount > 0) && (now - lastPacketMs < SIGNAL_TIMEOUT_MS);

  // 1. Targets: from the sticks, or the failsafe when the link is lost
  float thrT = 1000, pT = 0, rT = 0, yT = 0;
  float riseRate = THR_RISE, fallRate = THR_FALL;

  if (signalOk) {
    if (wasLost) {
      wasLost = false;
      recovering = true;
      Serial.println(">>> LINK BACK: ramping gently to the stick position <<<");
    }
    thrT = constrain(rx.throttle, 1000, 2000);
    pT = stickNorm(rx.pitch);
    rT = stickNorm(rx.roll);
    yT = stickNorm(rx.yaw);
    if (recovering) {
      riseRate = RECONNECT_RISE;
      if (fabsf(thrS - thrT) < 20.0f) recovering = false;
    }
    state = recovering ? "RECOVERING" : "NORMAL";
  } else if (packetCount > 0) {
    if (!wasLost) {
      wasLost = true;
      recovering = false;
      Serial.println("!!! LINK LOST: slow descent !!!");
    }
    thrT = 1000;               // throttle target goes to the bottom, slowly
    fallRate = FAILSAFE_FALL;
    state = enabled ? "FAILSAFE DESCENT" : "LINK LOST";
  }

  // 2. Smoothing
  if (thrT > thrS) thrS = fminf(thrS + riseRate * dt, thrT);
  else             thrS = fmaxf(thrS - fallRate * dt, thrT);
  float a = dt / (STICK_TAU + dt);
  pitchS += a * (pT - pitchS);
  rollS  += a * (rT - rollS);
  yawS   += a * (yT - yawS);

  // 3. Failsafe landing: once at idle for LANDED_STOP_MS, stop the motors
  if (enabled && !signalOk && thrS <= 1010.0f) {
    if (idleSinceMs == 0) idleSinceMs = now;
    if (now - idleSinceMs >= LANDED_STOP_MS) {
      enabled = false;
      thrS = 1000;
      Serial.println("Failsafe landing complete: motors STOPPED. Throttle stick down to re-enable.");
    }
  } else {
    idleSinceMs = 0;
  }

  // 4. Motor values
  for (int i = 0; i < 4; i++) out[i] = MOTOR_ARM;
  if (enabled) {
    float base = MOTOR_IDLE + (thrS - 1000.0f) * (MOTOR_MAX - MOTOR_IDLE) / 1000.0f;
    float p = pitchS * MIX_STRENGTH;   // + = forward
    float r = rollS  * MIX_STRENGTH;   // + = right
    float y = yawS   * MIX_STRENGTH;   // + = right
    float o[4];
    o[0] = base - p + r + y;   // M1 front-left
    o[1] = base + p - r + y;   // M2 rear-right
    o[2] = base - p - r - y;   // M3 front-right
    o[3] = base + p + r - y;   // M4 rear-left
    for (int i = 0; i < 4; i++) out[i] = constrain((int)o[i], MOTOR_FLOOR, 2000);
  }
  sendPulses(out);

  // 5. Status line once a second
  if (now - lastPrintMs > 1000) {
    lastPrintMs = now;
    Serial.printf("%-17s | stick thr %4d -> smoothed %5.0f | M1 %d M2 %d M3 %d M4 %d | good %u bad %u\n",
                  state, signalOk ? (int)rx.throttle : 0, thrS,
                  out[0], out[1], out[2], out[3],
                  (unsigned)rf_driver.rxGood(), (unsigned)rf_driver.rxBad());
  }
}