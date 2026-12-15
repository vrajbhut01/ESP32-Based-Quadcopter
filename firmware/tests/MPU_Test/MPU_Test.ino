/*
  MPU_Test.ino  -  MPU6500 / MPU6250 test for the ESP32 quadcopter
  Board: ESP32 Dev Module     Serial Monitor: 115200 baud, "Newline" line ending
  Wiring: SDA = GPIO21, SCL = GPIO22, 3.3V, GND, AD0 = GND (address 0x68)
  Power: USB only. No LiPo needed. NO PROPS. Motors are not used here.

  Drone directions used (same as the main sketch):
    X = front, Y = left, Z = up
    roll  > 0  : RIGHT side goes DOWN
    pitch > 0  : NOSE goes UP

  Serial commands (type the letter and press Enter):
    c  = calibrate gyro again (keep the drone still for 2 seconds)
    o  = set "level" here (the drone must be sitting flat on the table)
    r  = show RAW sensor axes only (use this to find how the MPU is turned)
    a  = show the angles (normal mode)
*/

#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_ADDR 0x68

// ---------- AXIS MAPPING (change these if the MPU is turned) ----------
// Sensor axes are numbered 0 = X, 1 = Y, 2 = Z (the arrows printed on the chip).
// DRONE_X (front) = SIGN_X * sensor[IDX_X], and so on.
// Start with the defaults below, then follow the tilt test and fix them.
int IDX_X = 0;  int SIGN_X = +1;   // which sensor axis points to the FRONT
int IDX_Y = 1;  int SIGN_Y = +1;   // which sensor axis points to the LEFT
int IDX_Z = 2;  int SIGN_Z = +1;   // which sensor axis points UP
// -----------------------------------------------------------------------

const float ACC_LSB = 8192.0;   // +-4 g
const float GYRO_LSB = 65.5;    // +-500 deg/s
const float ALPHA = 0.98;       // complementary filter

float gyroOff[3] = {0, 0, 0};   // raw gyro offsets (sensor axes)
float rollOff = 0, pitchOff = 0;
float roll = 0, pitch = 0;
bool rawMode = false;
unsigned long lastMicros = 0, lastPrint = 0;
long loopCount = 0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

// Reads accel (g) and gyro (deg/s, offset removed) in SENSOR axes
bool readMPU(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  for (int i = 0; i < 3; i++) {
    acc[i] = v[i] / ACC_LSB;
    gyr[i] = (v[4 + i] - gyroOff[i]) / GYRO_LSB;
  }
  return true;
}

void calibrateGyro() {
  Serial.println("Calibrating gyro... keep the drone STILL for 2 seconds");
  delay(500);
  float sum[3] = {0, 0, 0};
  int n = 0;
  for (int i = 0; i < 500; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);
    if (Wire.requestFrom(MPU_ADDR, 6) == 6) {
      for (int k = 0; k < 3; k++) {
        uint8_t hi = Wire.read();
        uint8_t lo = Wire.read();
        sum[k] += (int16_t)((hi << 8) | lo);
      }
      n++;
    }
    delay(4);
  }
  if (n > 0) for (int k = 0; k < 3; k++) gyroOff[k] = sum[k] / n;
  Serial.printf("Gyro offsets (raw): %.1f  %.1f  %.1f\n", gyroOff[0], gyroOff[1], gyroOff[2]);
}

// Convert sensor axes to drone axes, then compute accel angles
void accelAngles(float acc[3], float &rollA, float &pitchA) {
  float ax = SIGN_X * acc[IDX_X];
  float ay = SIGN_Y * acc[IDX_Y];
  float az = SIGN_Z * acc[IDX_Z];
  rollA  = atan2f(ay, az) * 57.29578f;
  pitchA = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("=== MPU test (props OFF) ===");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  uint8_t who = readReg(0x75);
  Serial.printf("WHO_AM_I = 0x%02X  ", who);
  if (who == 0x70) Serial.println("(MPU6500, OK)");
  else if (who == 0x71) Serial.println("(MPU6250/9250 family, OK)");
  else if (who == 0x68) Serial.println("(MPU6050 family, should still work)");
  else if (who == 0xFF) {
    Serial.println("(NO ANSWER)");
    Serial.println("Check: SDA->GPIO21, SCL->GPIO22, 3.3V, GND, AD0 to GND.");
    Serial.println("Try changing MPU_ADDR to 0x69 if AD0 is at 3.3V.");
    while (true) delay(1000);
  } else Serial.println("(unknown chip, but it answers. Continuing)");

  writeReg(0x6B, 0x80);  delay(100);   // reset
  writeReg(0x6B, 0x01);  delay(100);   // wake up, clock = gyro PLL
  writeReg(0x1A, 0x03);                // gyro low-pass about 42 Hz
  writeReg(0x1B, 0x08);                // gyro +-500 deg/s
  writeReg(0x1C, 0x08);                // accel +-4 g
  writeReg(0x1D, 0x03);                // accel low-pass about 44 Hz
  delay(100);

  calibrateGyro();

  float acc[3], gyr[3];
  if (readMPU(acc, gyr)) {
    float ra, pa;
    accelAngles(acc, ra, pa);
    roll = ra; pitch = pa;
  }
  lastMicros = micros();
  Serial.println("Commands: c = calibrate gyro, o = set level, r = raw axes, a = angles");
  Serial.println("Put the drone flat and still, then press 'o' once.");
}

void loop() {
  // ---- serial commands ----
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'c') { calibrateGyro(); lastMicros = micros(); }
    else if (ch == 'o') {
      float acc[3], gyr[3], ra, pa;
      float sr = 0, sp = 0;
      for (int i = 0; i < 100; i++) {
        if (readMPU(acc, gyr)) { accelAngles(acc, ra, pa); sr += ra; sp += pa; }
        delay(5);
      }
      rollOff = sr / 100.0; pitchOff = sp / 100.0;
      Serial.printf("Level set. rollOff = %.2f  pitchOff = %.2f\n", rollOff, pitchOff);
    }
    else if (ch == 'r') { rawMode = true;  Serial.println("RAW mode"); }
    else if (ch == 'a') { rawMode = false; Serial.println("ANGLE mode"); }
  }

  // ---- read sensor ----
  float acc[3], gyr[3];
  if (!readMPU(acc, gyr)) {
    Serial.println("I2C read error!");
    delay(100);
    return;
  }

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  lastMicros = now;
  if (dt <= 0 || dt > 0.1f) dt = 0.004f;

  // gyro in drone axes
  float gx = SIGN_X * gyr[IDX_X];   // about front axis
  float gy = SIGN_Y * gyr[IDX_Y];   // about left axis
  float rollRate  = gx;             // right side down = positive
  float pitchRate = -gy;            // nose up = positive

  float ra, pa;
  accelAngles(acc, ra, pa);
  roll  = ALPHA * (roll  + rollRate  * dt) + (1.0f - ALPHA) * ra;
  pitch = ALPHA * (pitch + pitchRate * dt) + (1.0f - ALPHA) * pa;
  loopCount++;

  // ---- print 10 times per second ----
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    if (rawMode) {
      Serial.printf("RAW acc g: X %6.2f  Y %6.2f  Z %6.2f   | gyro dps: X %7.1f  Y %7.1f  Z %7.1f\n",
                    acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2]);
    } else {
      Serial.printf("roll %6.1f  pitch %6.1f   (accel only: roll %6.1f pitch %6.1f)   loop %ld Hz\n",
                    roll - rollOff, pitch - pitchOff, ra - rollOff, pa - pitchOff, loopCount * 10);
    }
    loopCount = 0;
  }
  delayMicroseconds(2000);   // about 250 to 400 Hz loop
}
