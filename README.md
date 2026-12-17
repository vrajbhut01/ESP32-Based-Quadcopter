# ESP32-Based Quadcopter with Custom Flight Controller

Diploma project (ICT Engineering, Marwadi University, Rajkot): an ESP32 quadcopter with custom flight firmware, IMU-based stabilization (PID) and a handheld 433 MHz remote controller with a 3D-printed body.

![Quadcopter](media/quadcopter/quadcopter.png)

## Repository layout
| Folder | Contents |
|---|---|
| `firmware/quadcopter/Quadcopter_Tuning/` | **Current flight sketch**: IMU, PID, smoothing, failsafe, WiFi tuning page |
| `firmware/quadcopter/old/Quadcopter/` | Earlier version (radio, smoothing, failsafe; no IMU or PID) kept for reference |
| `firmware/remote/Remote_Flight/` | Remote sketch for the Arduino Nano |
| `firmware/tests/` | Bench tests: MPU_Test, Motor_Test, ESC_Calibrate (props OFF) |
| `web-tuning/` | Phone PID-tuning page and a mock server for testing it on a PC |
| `cad/remote/` | STL files for the remote body (trial prints) |
| `docs/` | Block diagrams, circuit diagrams, flowchart, hardware notes |
| `media/` | Photos and videos of the quadcopter and remote |

## Hardware
**Quadcopter:** ESP32 DevKit V1, MPU6250 IMU, BMP280, 35A 2-5S BLHeli_S 4-in-1 ESC, 4x MT2204 2300KV motors, 3S 1500 mAh LiPo, 5V buck converter, 433 MHz receiver.
**Remote:** Arduino Nano, 2 joystick modules, 433 MHz transmitter, 2 Li-ion cells (2-cell socket), on/off switch.

See [docs/hardware.md](docs/hardware.md) for pin maps.

## Firmware flowchart
```mermaid
flowchart TD
  subgraph R["Remote Controller"]
    R1(["Power ON<br/>read 2 joysticks (calibrate, smooth)"]) --> R2["Pack 4 channels (T, Y, P, R)<br/>send via 433 MHz TX"]
  end
  subgraph Q["Quadcopter (Flight Controller)"]
    Q1(["Power ON<br/>initialise ESP32, IMU, ESC, RF, WiFi AP"]) --> Q2["Receive RF packet<br/>(throttle, yaw, pitch, roll)"]
    Q2 --> Q3{"Link OK?"}
    Q3 -->|Yes| Q4["Read IMU + complementary filter<br/>(roll, pitch angles)"]
    Q4 --> Q5["PID angle control<br/>+ stick mixer"]
    Q5 --> Q6["Send ESC signals<br/>to 4 brushless motors"]
    Q6 -->|repeat every loop| Q2
    Q3 -->|No| F["Failsafe: slow descent,<br/>motors off"]
    F --> Q6
  end
  P["Smartphone (WiFi)<br/>live PID tuning"]
  R2 -.->|"433 MHz RF"| Q2
  P -.->|"WiFi"| Q5
```

## Block diagrams
![Quadcopter block diagram](docs/diagrams/quadcopter_block_diagram.png)
![Remote block diagram](docs/diagrams/remote_block_diagram.png)

## Circuit diagrams
![Quadcopter circuit](docs/diagrams/quadcopter_circuit_diagram.png)
![Remote circuit](docs/diagrams/remote_circuit_diagram.png)

## Software
Arduino IDE / VS Code, RadioHead library (RH_ASK, 2000 bps, 4 x int16 packet: throttle, yaw, pitch, roll, 1000-2000).

Each sketch sits in a folder with the same name as its `.ino` file, as the Arduino IDE requires. Board: ESP32 Dev Module, Serial Monitor 115200 baud.

## Safety
Props OFF for all bench tests. Do tethered tests before free flight. Fly in an open field.
