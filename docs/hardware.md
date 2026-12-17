# Hardware notes

Circuit diagrams (Proteus) are in [diagrams/](diagrams).

## Quadcopter (ESP32 DevKit V1)
| Item | Pin / detail |
|---|---|
| Motor signals (flight sketch) | `MOTOR_PINS = {14, 27, 26, 25}` for M1 front-left, M2 rear-right, M3 front-right, M4 rear-left |
| 433 MHz receiver | `RH_ASK(2000, 5, 32, 33)`, DATA on GPIO 5 |
| MPU6250 / BMP280 | I2C: SDA = GPIO 21, SCL = GPIO 22, powered from the ESP32 3.3V pin (MPU address 0x68) |
| ESC | 35A BLHeli_S 4-in-1, arm with 1000 us |
| Battery | 3S 1500 mAh LiPo; 5V buck converter feeds the ESP32 VIN |
| IMU axes | X toward front, Y left, Z up |

## Remote (Arduino Nano)
| Item | Pin / detail |
|---|---|
| Throttle / Yaw / Pitch / Roll | A0 / A1 / A2 / A3 |
| 433 MHz transmitter | `RH_ASK(2000, 11, 12, 10)`, DATA on D12 |
| Power | 2 Li-ion cells through an on/off switch |
| Calibration | Optional stick-end calibration mode in `Remote_Flight.ino` (`CALIBRATE_ENDS`) |

## Code notes
- The WiFi access point name and password are set in `Quadcopter_Tuning.ino` (`AP_NAME`, `AP_PASS`). Change the password if you make the repo public.
- Saved PID gains on the ESP32 override the defaults in the sketch.
