# ESP32-Based Quadcopter with Custom Flight Controller

Diploma project (ICT Engineering, Marwadi University, Rajkot): an ESP32 quadcopter with custom flight firmware, IMU-based stabilization (PID) and a handheld 433 MHz remote controller with a 3D-printed body.

## Repository layout
| Folder | Contents |
|---|---|
| `firmware/quadcopter/Quadcopter_Tuning/` | **Current flight sketch**: IMU, PID, smoothing, failsafe, WiFi tuning page (http://192.168.4.1) |
| `firmware/quadcopter/old/Quadcopter/` | Earlier version (radio, smoothing, failsafe; no IMU or PID) kept for reference |
| `firmware/remote/Remote_Flight/` | Remote sketch for the Arduino Nano |
| `firmware/tests/` | Bench tests: MPU_Test, Motor_Test, ESC_Calibrate (props OFF) |
| `web-tuning/` | Standalone phone PID-tuning page and mock server (the page is also built into the flight sketch) |
| `cad/remote/` | STL files for the remote body (trial prints) |
| `docs/` | Diagrams, review presentation, hardware notes, test log |
| `media/` | Photos and videos of the quadcopter and remote |

## Hardware
**Quadcopter:** ESP32 DevKit V1, MPU6250 IMU, BMP280, 35A 2-5S BLHeli_S 4-in-1 ESC, 4x MT2204 2300KV motors, 3S 1500 mAh LiPo, 5V buck converter, 433 MHz receiver.
**Remote:** Arduino Nano, 2 joystick modules, 433 MHz transmitter, 2 Li-ion cells (2-cell socket), on/off switch.

See [docs/hardware.md](docs/hardware.md) for pin maps and [docs/diagrams](docs/diagrams) for block and circuit diagrams.

## Software
Arduino IDE / VS Code, RadioHead library (RH_ASK, 2000 bps, 4 x int16 packet: throttle, yaw, pitch, roll, 1000-2000).

## Safety
Props OFF for all bench tests. Do tethered tests before free flight. Fly in an open field.

## Status
See [docs/test-log.md](docs/test-log.md).

## Uploading sketches
Each sketch sits in a folder with the same name as its `.ino` file, as the Arduino IDE requires. Board: ESP32 Dev Module, Serial Monitor 115200 baud.
