/*
  ESC_Calibrate.ino  -  throttle-range calibration for ONE ESC channel at a time.
  PROPS OFF!  Hold or strap the drone so it cannot move.
  Board: ESP32 Dev Module     Serial Monitor: 115200 baud, line ending "Newline"

  Channels (same as the flight sketch, by position):
    1 = front-left (GPIO27)   2 = rear-right (GPIO26)
    3 = front-right (GPIO25)  4 = rear-left (GPIO14)

  Procedure (example for channel 2). The LiPo stays DISCONNECTED until step 4.
    1. Upload this sketch, open the Serial Monitor. All channels send 1000 us.
    2. Type   2   and press Enter    (selects channel 2, nothing is sent yet)
    3. Type   h   and press Enter    (channel 2 now sends 2000 us, the others stay 1000)
    4. NOW connect the LiPo. Listen to the ESC: it should beep to show it saw the
       maximum throttle. Wait until the beeps finish (about 3 to 5 seconds).
    5. Type   l   and press Enter    (everything goes back to 1000 us)
    6. Listen for the confirmation beeps (minimum throttle stored). Wait until they finish.
    7. Disconnect the LiPo. Type   x   to reset.
  Then repeat for the next channel, and finally test the start values with Motor_Test.ino.

  If anything goes wrong, type   x   (or just disconnect the LiPo).
  After 90 seconds at 2000 us the sketch goes back to 1000 us by itself.
*/

const int PINS[4] = {27, 26, 25, 14};
const unsigned long LOOP_US = 4000;        // 250 Hz
const unsigned long HIGH_TIMEOUT_MS = 90000;

int us[4] = {1000, 1000, 1000, 1000};
int ch = 0;                                // selected channel 1..4, 0 = none
unsigned long highSinceMs = 0, lastLoopUs = 0;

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

void allLow() {
  for (int i = 0; i < 4; i++) us[i] = 1000;
  highSinceMs = 0;
}

void printState() {
  Serial.printf("selected channel: %d | sending: ch1 %d  ch2 %d  ch3 %d  ch4 %d\n",
                ch, us[0], us[1], us[2], us[3]);
}

void handleLine(String s) {
  s.trim();
  s.toLowerCase();
  if (s.length() == 0) return;

  if (s == "1" || s == "2" || s == "3" || s == "4") {
    allLow();
    ch = s.toInt();
    Serial.printf("Channel %d selected. Nothing is sent yet. LiPo must still be DISCONNECTED.\n", ch);
    Serial.println("Type h to send 2000 us on this channel, then connect the LiPo.");
  } else if (s == "h") {
    if (ch == 0) {
      Serial.println("Select a channel first (1 to 4).");
    } else {
      allLow();
      us[ch - 1] = 2000;
      highSinceMs = millis();
      Serial.printf("Channel %d now sends 2000 us. Connect the LiPo now, wait for the beeps to finish, then type l.\n", ch);
    }
  } else if (s == "l") {
    allLow();
    Serial.println("All channels 1000 us. Listen for the confirmation beeps. Then disconnect the LiPo and type x.");
  } else if (s == "x") {
    allLow();
    ch = 0;
    Serial.println("Reset. All channels 1000 us.");
  } else {
    Serial.println("Commands: 1-4 select channel, h = 2000 us, l = 1000 us, x = reset");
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
  Serial.println("=== ESC calibration helper (PROPS OFF, LiPo DISCONNECTED) ===");
  Serial.println("Type a channel number 1-4, then h, then connect the LiPo. See the top of the sketch.");
  lastLoopUs = micros();
}

void loop() {
  if (Serial.available()) {
    handleLine(Serial.readStringUntil('\n'));
  }

  if (highSinceMs != 0 && millis() - highSinceMs > HIGH_TIMEOUT_MS) {
    allLow();
    Serial.println("90 s at 2000 us: back to 1000 us on all channels.");
    printState();
  }

  if (micros() - lastLoopUs >= LOOP_US) {
    lastLoopUs = micros();
    sendPulses(us);
  }
}
