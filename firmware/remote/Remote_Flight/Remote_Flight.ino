/*
  Remote_Flight.ino  -  Arduino Nano remote for the ESP32 quadcopter (433 MHz, RadioHead ASK)

  Same packet and same wiring as your old remote sketch:
    A0 = throttle, A1 = yaw, A2 = pitch, A3 = roll, 433 MHz transmitter DATA on D12, speed 2000.

  What is new:
    1. Optional "calibrate ends" mode: finds the real minimum and maximum of every stick,
       so full stick really gives 1000 / 2000 (and full authority on the drone).
    2. At power-up the remote checks that yaw, pitch and roll are centered. If they are not,
       the LED on the Nano blinks and NOTHING is sent until you center the sticks
       (so a wrong center can never be locked in).
    3. The bottom of the throttle stick always sends exactly 1000.
    4. No fixed 20 ms delay (the radio needs about 90 ms per packet anyway), and the Serial
       printout is only once per second.

  How to use it:
    A. Upload with CALIBRATE_ENDS = true. Open the Serial Monitor (115200). Move EVERY stick to
       ALL its ends a few times (throttle all the way down and all the way up; the other three
       left/right and up/down; also circle them). Read the numbers: they are the min..max seen.
    B. Write them into the XXX_MIN / XXX_MAX lines below, set CALIBRATE_ENDS = false, upload again.
    C. Power the remote with yaw, pitch and roll centered and the throttle down.
*/

#include <RH_ASK.h>
#include <SPI.h>

// RadioHead ASK driver: speed, RX pin (not used), TX pin = D12, PTT pin (not used)
RH_ASK rf_driver(2000, 11, 12, 10);

// Data packet (must be identical on the drone)
struct DroneData {
  int16_t throttle;
  int16_t yaw;
  int16_t pitch;
  int16_t roll;
};
DroneData payload;

// ================== SETTINGS ==================
const bool CALIBRATE_ENDS = false;   // true = only measure the stick ends, send nothing

// Raw stick ends (ADC 0..1023). Defaults are the full range; replace them with your measured values.
const int THR_MIN = 0, THR_MAX = 1023;
const int YAW_MIN = 0, YAW_MAX = 1023;
const int PIT_MIN = 0, PIT_MAX = 1023;
const int ROL_MIN = 0, ROL_MAX = 1023;

const int DEADBAND     = 15;    // microseconds around 1500 that become exactly 1500
const int THR_LOW_ZONE = 25;    // microseconds: the bottom of the throttle stick sends exactly 1000
const int CENTER_LOW   = 420;   // a centered stick must read between these two raw values
const int CENTER_HIGH  = 604;
const int LED_PIN      = 13;    // Nano built-in LED
// ==============================================

int centerYaw = 512, centerPit = 512, centerRol = 512;

// Averages many ADC readings to get a stable value
int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 50; i++) {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / 50;
}

bool centerOk(int v) {
  return v >= CENTER_LOW && v <= CENTER_HIGH;
}

// Throttle: linear, 1000 at the bottom, 2000 at the top, exactly 1000 in the low zone
int16_t mapThrottle(int raw) {
  raw = constrain(raw, THR_MIN, THR_MAX);
  long v = map(raw, THR_MIN, THR_MAX, 1000, 2000);
  if (v < 1000 + THR_LOW_ZONE) v = 1000;
  return (int16_t)constrain(v, 1000, 2000);
}

// Centered sticks: 1000 .. 1500 .. 2000 around the measured center
int16_t mapCentered(int raw, int mn, int center, int mx) {
  center = constrain(center, mn + 20, mx - 20);
  raw = constrain(raw, mn, mx);
  long v;
  if (raw < center) v = map(raw, mn, center, 1000, 1500);
  else              v = map(raw, center, mx, 1500, 2000);
  if (abs(v - 1500) <= DEADBAND) v = 1500;
  return (int16_t)constrain(v, 1000, 2000);
}

// Calibrate mode: show the smallest and largest raw value seen for every stick
void calibrateLoop() {
  static int mn[4] = {1023, 1023, 1023, 1023};
  static int mx[4] = {0, 0, 0, 0};
  static unsigned long last = 0;
  const int pins[4] = {A0, A1, A2, A3};
  for (int i = 0; i < 4; i++) {
    int v = analogRead(pins[i]);
    if (v < mn[i]) mn[i] = v;
    if (v > mx[i]) mx[i] = v;
  }
  if (millis() - last >= 300) {
    last = millis();
    Serial.print(F("THR ")); Serial.print(mn[0]); Serial.print(F("..")); Serial.print(mx[0]);
    Serial.print(F(" | YAW ")); Serial.print(mn[1]); Serial.print(F("..")); Serial.print(mx[1]);
    Serial.print(F(" | PIT ")); Serial.print(mn[2]); Serial.print(F("..")); Serial.print(mx[2]);
    Serial.print(F(" | ROL ")); Serial.print(mn[3]); Serial.print(F("..")); Serial.println(mx[3]);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(500);

  if (!rf_driver.init()) {
    Serial.println(F("RF Transmitter init failed! Check connections."));
  } else {
    Serial.println(F("RF Transmitter initialized successfully."));
  }

  if (CALIBRATE_ENDS) {
    Serial.println(F("CALIBRATE MODE: move every stick to all its ends. Nothing is sent."));
    return;
  }

  // Measure the centers, and wait until yaw, pitch and roll really are centered
  while (true) {
    centerYaw = readAvg(A1);
    centerPit = readAvg(A2);
    centerRol = readAvg(A3);
    if (centerOk(centerYaw) && centerOk(centerPit) && centerOk(centerRol)) break;
    Serial.print(F("Sticks NOT centered: YAW ")); Serial.print(centerYaw);
    Serial.print(F(" PIT ")); Serial.print(centerPit);
    Serial.print(F(" ROL ")); Serial.println(centerRol);
    for (int i = 0; i < 4; i++) {          // blink = center the sticks
      digitalWrite(LED_PIN, HIGH); delay(100);
      digitalWrite(LED_PIN, LOW);  delay(100);
    }
  }
  digitalWrite(LED_PIN, LOW);
  Serial.print(F("Centers -> YAW: ")); Serial.print(centerYaw);
  Serial.print(F(" | PIT: "));         Serial.print(centerPit);
  Serial.print(F(" | ROL: "));         Serial.println(centerRol);
}

void loop() {
  if (CALIBRATE_ENDS) {
    calibrateLoop();
    return;
  }

  // 1. Read and map the sticks
  payload.throttle = mapThrottle(analogRead(A0));
  payload.yaw      = mapCentered(analogRead(A1), YAW_MIN, centerYaw, YAW_MAX);
  payload.pitch    = mapCentered(analogRead(A2), PIT_MIN, centerPit, PIT_MAX);
  payload.roll     = mapCentered(analogRead(A3), ROL_MIN, centerRol, ROL_MAX);

  // 2. Transmit the packet (about 90 ms of air time)
  rf_driver.send((uint8_t *)&payload, sizeof(payload));
  rf_driver.waitPacketSent();

  // 3. Print once per second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print(F("THR: ")); Serial.print(payload.throttle);
    Serial.print(F(" | YAW: ")); Serial.print(payload.yaw);
    Serial.print(F(" | PIT: ")); Serial.print(payload.pitch);
    Serial.print(F(" | ROL: ")); Serial.println(payload.roll);
  }
}