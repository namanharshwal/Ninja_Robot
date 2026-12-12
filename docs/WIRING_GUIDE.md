# Complete Hardware Wiring Guide — Ninja Robot (Raspberry Pi 4B)

> **CRITICAL SAFETY RULE:** **NEVER** power servo motors (neck or arms) from the Raspberry Pi's 5V GPIO pins! Servos draw high current spikes (1–2A+ under load) that cause Raspberry Pi brownouts, reboot loops, and permanent GPIO damage. Always feed servo power through an **external 5V 5A–6A DC-DC Buck Converter / UBEC** wired to the **PCA9685 green `V+` terminal block**, and tie **all grounds (`GND`) together**.

---

## 1. Current Bench Setup — PCA9685 + 2 Neck Servos + USB Camera

### A. PCA9685 16-Channel PWM Driver ↔ Raspberry Pi 4B

| PCA9685 Pin | Raspberry Pi 4B Pin (Physical) | BCM GPIO | Purpose |
| :--- | :--- | :--- | :--- |
| **`VCC`** | **Pin 1** (`3.3V Power`) | — | Logic power for PCA9685 I2C chip (3.3V safe!) |
| **`GND`** | **Pin 6** (or Pin 9) (`GND`) | — | Common I2C / logic ground |
| **`SDA`** | **Pin 3** | **GPIO 2** (`I2C1 SDA`) | I2C Data |
| **`SCL`** | **Pin 5** | **GPIO 3** (`I2C1 SCL`) | I2C Clock |
| **`OE`** | Leave unconnected (or GND) | — | Output Enable (active LOW internally pulled down) |
| **`V+` (Green Screw Terminal)** | **External 5V–6V 5A Buck `+5V`** | — | **Motor/Servo power rail ONLY** (Do NOT connect to Pi 5V!) |
| **`GND` (Green Screw Terminal)** | **External 5V Buck `GND` + Pi `GND`** | — | Common power ground |

```text
  Raspberry Pi 4B (40-Pin Header)              PCA9685 Module
  ┌─────────────────────────┐                 ┌──────────────────────────┐
  │ Pin 1  (3.3V)  ─────────┼─────────────────┼─► VCC                    │
  │ Pin 3  (GPIO2 / SDA) ───┼─────────────────┼─► SDA                    │
  │ Pin 5  (GPIO3 / SCL) ───┼─────────────────┼─► SCL                    │
  │ Pin 6  (GND)   ─────────┼────────┬────────┼─► GND                    │
  └─────────────────────────┘        │        │                          │
                                     │        │   [Green Terminal Block] │
  External 5V 5A Buck / UBEC         │        │                          │
  ┌─────────────────────────┐        │        │   V+  ◄── +5V (Buck)     │
  │ +5V Out ────────────────┼────────┼────────┼──┘                       │
  │ GND     ────────────────┴────────┴────────┼──► GND                   │
  └───────────────────────────────────────────┴──────────────────────────┘
```

### B. Servo Channel Assignments on PCA9685 (`0x40`, 50 Hz)

Standard servo connector colors: **Brown/Black = GND**, **Red = V+ (5V)**, **Orange/Yellow = PWM Signal**.
*(On PCA9685 header pins: top row = `PWM` signal, middle = `V+`, bottom = `GND`.)*

| PCA9685 Channel | Joint | Function | Status |
| :--- | :--- | :--- | :--- |
| **`CH 0`** | **Neck Pan** | Left / Right head tracking | **Connected Now** |
| **`CH 1`** | **Neck Tilt** | Up / Down head tracking | **Connected Now** |
| **`CH 2`** | **Left Shoulder** | Left arm Up / Down | Client Assembly |
| **`CH 3`** | **Left Elbow** | Left forearm bend | Client Assembly |
| **`CH 4`** | **Right Shoulder** | Right arm Up / Down | Client Assembly |
| **`CH 5`** | **Right Elbow** | Right forearm bend | Client Assembly |
| `CH 6–15` | Spare | Future expansion | Unused |

### C. USB Camera & Audio (Connected Now)
- **Head Camera + Mic:** Connect USB camera (`EMEET SmartCam C950` / head camera) to any Raspberry Pi 4B USB port (`USB 2.0` or `USB 3.0`). Auto-detected on `/dev/video0` and ALSA USB audio.
- **Speaker Output:** Connect powered mini speaker / amp to the Raspberry Pi **3.5mm Audio Jack** (or HDMI audio).

---

## 2. Client Final Assembly Wiring (Connect Later)

### A. `L298N` Dual H-Bridge DC Motor Driver ↔ Base Wheel Motors

> **Note:** Remove the `12V/5V` regulator jumper if supplying >12V, or leave onboard regulator enabled if using a `7.4V–12V` Li-Ion battery pack (do NOT feed L298N `5V` back into Pi `5V` if Pi already has its own buck converter). **Tie Battery/L298N `GND` to Pi `GND`.**

| L298N Pin | Raspberry Pi 4B Physical Pin | BCM GPIO | Function |
| :--- | :--- | :--- | :--- |
| **`ENA`** | **Pin 32** | **GPIO 12** | Left Motor PWM Speed |
| **`IN1`** | **Pin 29** | **GPIO 5** | Left Motor Direction A |
| **`IN2`** | **Pin 31** | **GPIO 6** | Left Motor Direction B |
| **`ENB`** | **Pin 33** | **GPIO 13** | Right Motor PWM Speed |
| **`IN3`** | **Pin 38** | **GPIO 20** | Right Motor Direction A |
| **`IN4`** | **Pin 40** | **GPIO 21** | Right Motor Direction B |
| **`GND`** | **Pin 34** (or common rail) | — | Common Ground |
| **`+12V`** | Motor Battery `+` (`7.4V–12V`) | — | Wheel Motor Supply |

### B. Front `HC-SR04` Ultrasonic Sensor ↔ Bidirectional Level Shifter (3.3V ↔ 5V)

> `HC-SR04` outputs `5V` on `ECHO`. Connecting `5V` directly to Raspberry Pi GPIO `3.3V` pins will damage the Pi. Always wire through the **4-Channel 3.3V/5V Logic Level Shifter**.

| HC-SR04 Pin | Level Shifter (`HV` Side) | Level Shifter (`LV` Side) | Raspberry Pi 4B Pin |
| :--- | :--- | :--- | :--- |
| **`VCC`** | `HV` (`5V`) + Sensor `VCC` | `LV` (`3.3V`) | **Pin 4 (`5V`)** -> `HV`, **Pin 17 (`3.3V`)** -> `LV` |
| **`GND`** | `GND` | `GND` | **Pin 20 (`GND`)** |
| **`TRIG`** | `HV1` | `LV1` | **Pin 16 (`GPIO 23`)** |
| **`ECHO`** | `HV2` | `LV2` | **Pin 18 (`GPIO 24`)** |

### C. External `HC-05` Bluetooth SPP Module ↔ Hardware UART

> Enable UART & disable serial login console via `sudo raspi-config nonint do_serial_cons 1 && sudo raspi-config nonint do_serial_hw 0`. Use a 1kΩ / 2kΩ resistor divider (or spare Level Shifter channel `HV3/LV3`) on `HC-05 RXD` since Pi `TXD0` is `3.3V` and `HC-05 RXD` tolerates `3.3V` (and level-shifting keeps signal clean).

| HC-05 Pin | Connection | Raspberry Pi 4B Pin |
| :--- | :--- | :--- |
| **`VCC`** | `5V` (or `3.3V` depending on carrier board) | **Pin 2 (`5V`)** |
| **`GND`** | Common Ground | **Pin 14 (`GND`)** |
| **`TXD`** | Direct (`3.3V` logic) | **Pin 10 (`GPIO 15 / RXD0`)** |
| **`RXD`** | Via 3.3V level shifter / divider | **Pin 8 (`GPIO 14 / TXD0`)** |

### D. Dual Displays (Face + Chest)

| Display | Port on Raspberry Pi 4B | Resolution | Purpose |
| :--- | :--- | :--- | :--- |
| **4" Face HDMI LCD** (`XPT2046`) | **Micro-HDMI 0 (`HDMI-A-1`)** + 5V USB power (`Power Only` port) | `800x480` | Animated eyes, expressions & lip-sync mouth |
| **7" Chest Display** | **Micro-HDMI 1 (`HDMI-A-2`)** or **`DSI-1`** (current dev panel) | `800x480` / `1024x600` | Touch dashboard, face enrollment, school UI |

---

## 3. Verifying Connections on the Pi

After wiring the `PCA9685` and enabling I2C (`sudo raspi-config nonint do_i2c 0`):

```bash
i2cdetect -y 1
```
You should see **`40`** at address `0x40` (and **`70`** for the PCA9685 all-call address). Then run:
```bash
./build/ninja_robot_calib neck /home/roboroid/Ninja_Robot
```
