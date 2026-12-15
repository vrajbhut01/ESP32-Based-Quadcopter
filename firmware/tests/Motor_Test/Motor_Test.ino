/*
  Motor_Test.ino  -  test ONE motor channel at a time.   PROPS OFF!
  Board: ESP32 Dev Module     Serial Monitor: 115200 baud, line ending "Newline"

  Motor pins (same as the flight sketch, by POSITION on the real drone):
    1 = GPIO27 (front-left)    2 = GPIO26 (rear-right)
    3 = GPIO25 (front-right)   4 = GPIO14 (rear-left)

  Power-up order:
    1. ESP32 on USB, open the Serial Monitor.
    2. Wait for "ARMED - you can connect the LiPo now" (the sketch sends 1000 us).
    3. Connect the LiPo. Wait for the ESC start-up beeps to finish.
    4. Type commands in the Serial Monitor and press Enter.

  Commands:
    1 2 3 4   select that motor (the others stay at 1000)
    5         select ALL motors together
    0         select none and stop everything (all 1000)
    1050..1600  (a number)  set the selected motor(s) to that value in microseconds
    +  / -    change the selected motor(s) by 10 us
    u  / d    change the selected motor(s) by 50 us
    x         stop everything (all 1000)
  For safety, everything goes back to 1000 if no command arrives for 20 seconds.
  The highest value allowed is 1600.
*/

const int PINS[4] = {27, 26, 25, 14};
const int MIN_US = 1000;
const int MAX_US = 1600;
const unsigned long LOOP_US = 4000;        // 250 Hz, same as the flight sketch
const unsigned long TIMEOUT_MS = 20000;

int us[4] = {1000, 1000, 1000, 1000};
int sel = 0;                               // 0 = none, 1..4 = one motor, 5 = all
unsigned long lastCmdMs = 0, lastLoopUs = 0;
bool armed = false;

void sendPulses(const int u[4]) {
  int w[4];
  bool high[4] = {true, true, true, true};
  int remaining = 4;
  for (int i = 0; i < 4; i++) w[i] = constrain(u[i], 1000, 2000);
  for (int i = 0; i < 4; i++) digitalWrite(PINS[i], HIGH);
  unsigned long t = micros();
  while (remaining > 0) {
    unsigned long e = micros() - t;
    for (int i = 0; i < 4; i++) {
      if (high[i] && e >= (unsigned long)w[i]) {
        digitalWrite(PINS[i], LOW);
        high[i] = false;
        remaining--;
      }
    }
  }
}

void stopAll() {
  for (int i = 0; i < 4; i++) us[i] = MIN_US;
}

void applyValue(int v) {
  v = constrain(v, MIN_US, MAX_US);
  if (sel >= 1 && sel <= 4) us[sel - 1] = v;
  else if (sel == 5) for (int i = 0; i < 4; i++) us[i] = v;
}

int currentValue() {
  if (sel >= 1 && sel <= 4) return us[sel - 1];
  if (sel == 5) return us[0];
  return MIN_US;
}

void printState() {
  Serial.printf("selected: %s | M1 %d  M2 %d  M3 %d  M4 %d\n",
                sel == 0 ? "none" : (sel == 5 ? "ALL" : (String("M") + sel).c_str()),
                us[0], us[1], us[2], us[3]);
}

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  lastCmdMs = millis();

  if (s.length() == 1 && s[0] >= '0' && s[0] <= '5') {
    sel = s[0] - '0';
    if (sel == 0) stopAll();
    else {
      // when you change the selection, everything else goes back to 1000
      stopAll();
    }
  } else if (s == "x" || s == "X") {
    stopAll();
    sel = 0;
  } else if (s == "+") applyValue(currentValue() + 10);
  else if (s == "-") applyValue(currentValue() - 10);
  else if (s == "u") applyValue(currentValue() + 50);
  else if (s == "d") applyValue(currentValue() - 50);
  else if (s.toInt() >= 1000) {
    if (sel == 0) Serial.println("Select a motor first (1 to 5).");
    else applyValue(s.toInt());
  } else {
    Serial.println("Unknown command. See the list at the top of the sketch.");
  }
  printState();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 4; i++) {
    pinMode(PINS[i], OUTPUT);
    digitalWrite(PINS[i], LOW);
  }
  Serial.println();
  Serial.println("=== Motor test (PROPS OFF) ===");
  Serial.println("Sending 1000 us to all motors for 4 seconds...");
  unsigned long t0 = millis(), lastPulse = 0;
  while (millis() - t0 < 4000) {
    if (millis() - lastPulse >= 4) {
      lastPulse = millis();
      sendPulses(us);
    }
  }
  armed = true;
  Serial.println("ARMED - you can connect the LiPo now (if not already connected).");
  Serial.println("Commands: 1-4 = one motor, 5 = all, 0/x = stop, number = value in us, + - u d = change");
  lastCmdMs = millis();
  lastLoopUs = micros();
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleLine(line);
  }

  if (millis() - lastCmdMs > TIMEOUT_MS) {
    bool anyOn = false;
    for (int i = 0; i < 4; i++) if (us[i] > MIN_US) anyOn = true;
    if (anyOn) {
      stopAll();
      sel = 0;
      Serial.println("No command for 20 s: everything stopped.");
    }
    lastCmdMs = millis();
  }

  if (micros() - lastLoopUs >= LOOP_US) {
    lastLoopUs = micros();
    sendPulses(us);
  }
}
