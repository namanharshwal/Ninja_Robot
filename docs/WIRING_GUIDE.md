# Complete Hardware & Power Wiring Guide — Ninja Robot (Raspberry Pi 4B)

> **CRITICAL SAFETY RULES (READ BEFORE POWERING ON):**
> 1. **Common Ground (`GND`) Everywhere:** Tie the **12V battery `-`**, **ZK-5AD `GND`**, **external 5V Buck `GND`**, **PCA9685 `GND`**, **Level Shifter `GND`**, **HC-SR04 `GND`**, **HC-05 `GND`**, and **Raspberry Pi `GND`** together at one star-ground terminal block. Without a common ground, PWM and UART signals will float or behave unpredictably.
> 2. **Never Power Servos or Motors from Raspberry Pi 5V Pins:** Always feed servos from a dedicated **5V 5A–6A UBEC / Buck Converter** into the **PCA9685 green `V+` screw terminal**, and feed the **`ZK-5AD`** motor power `VCC/GND` directly from the **12V battery**.
> 3. **Level-Shift `HC-SR04` (`5V` → `3.3V`):** `HC-SR04` outputs `5V` on `ECHO`, which will permanently burn a Raspberry Pi `3.3V` GPIO pin if wired directly. Always route `TRIG` & `ECHO` through the **4-Channel `3.3V ↔ 5V` Bidirectional Logic Level Shifter**.
> 4. **Logic Compatibility of `ZK-5AD` (`TA6586`):** The `ZK-5AD` accepts `2.2V–6.0V` control logic natively, so Raspberry Pi `3.3V` GPIOs (`D0–D3`) wire directly with **no enable jumpers (`ENA/ENB` not needed)**.

---

## 1. System Power Architecture (12V Battery + Dual 5V Buck Rails)

Recommended power source: **12V (`3S` Li-Ion `11.1V–12.6V` or 12V SLA/LiFePO4 Battery Pack)** with a **10A main fuse + SPST emergency toggle switch** in series with Battery `+`.

```text
  [12V Battery Pack (+)] ──► [10A Fuse + Main Power Switch] ──┬──► ZK-5AD Motor VCC (+12V IN) ──► 2× GA25-370 12V 60RPM Rear Motors
                                                              │
                                                              ├──► 5V 3A/5A Buck Converter #1 (Logic Rail) ──► Raspberry Pi 4B USB-C + 4" & 7" Display USB Power
                                                              │
                                                              └──► 5V 6A UBEC / Buck #2 (Servo Rail) ──► PCA9685 Green Terminal Block [V+] (CH0–CH5 Servos)

  [12V Battery Pack (-)] ─────────────────────────────────────┴──► STAR COMMON GND BUS (Pi GND + ZK-5AD GND + Buck1/2 GND + PCA9685 GND + Sensors GND)
```

---

## 2. Full Raspberry Pi 4B 40-Pin GPIO Assignment Map (Zero Conflicts)

| Physical Pin | BCM GPIO | Connected Module | Module Pin | Signal / Direction |
| :--- | :--- | :--- | :--- | :--- |
| **Pin 1** | `3.3V` | `PCA9685` | `VCC` | `3.3V` I2C chip logic power |
| **Pin 2** | `5V` | `HC-05` Bluetooth | `VCC` | `5V` module power (or Pin 17 if bare `3.3V` board) |
| **Pin 3** | **GPIO 2** | `PCA9685` | `SDA` | I2C1 Data (`0x40`) |
| **Pin 4** | `5V` | Level Shifter & `HC-SR04` | `HV` / `VCC` | `5V` high-side reference & sensor supply |
| **Pin 5** | **GPIO 3** | `PCA9685` | `SCL` | I2C1 Clock (`0x40`) |
| **Pin 6** | `GND` | `PCA9685` | `GND` | Common logic ground |
| **Pin 8** | **GPIO 14** (`TXD0`) | `HC-05` | `RXD` | Pi UART TX (`3.3V`) → HC-05 RX (`3.3V` TTL) |
| **Pin 10** | **GPIO 15** (`RXD0`) | `HC-05` | `TXD` | HC-05 TX (`3.3V` TTL) → Pi UART RX |
| **Pin 14** | `GND` | `HC-05` | `GND` | Common ground |
| **Pin 16** | **GPIO 23** | Level Shifter `LV1` (`HV1` → `HC-SR04 TRIG`) | `LV1` / `TRIG` | Ultrasonic trigger pulse (`Output`) |
| **Pin 17** | `3.3V` | Level Shifter | `LV` | `3.3V` low-side reference |
| **Pin 18** | **GPIO 24** | Level Shifter `LV2` (`HV2` ← `HC-SR04 ECHO`) | `LV2` / `ECHO` | Ultrasonic echo return (`Input Pull-Down`) |
| **Pin 20** | `GND` | Level Shifter & `HC-SR04` | `GND` | Common ground |
| **Pin 29** | **GPIO 5** | **`ZK-5AD`** | **`D1`** | **Left Rear Wheel Reverse PWM** |
| **Pin 31** | **GPIO 6** | **`ZK-5AD`** | **`D3`** | **Right Rear Wheel Reverse PWM** |
| **Pin 32** | **GPIO 12** | **`ZK-5AD`** | **`D0`** | **Left Rear Wheel Forward PWM** |
| **Pin 33** | **GPIO 13** | **`ZK-5AD`** | **`D2`** | **Right Rear Wheel Forward PWM** |
| **Pin 34** | `GND` | **`ZK-5AD`** | `GND` | Common logic ground |
| **Pins 38 & 40** | `GPIO 20 & 21` | *Spare / Unconnected* | — | Reserved free under `ZK-5AD` mode |

---

## 3. Chassis & Base Wheel Drive (`ZK-5AD Dual-Channel 5A` + `2× GA25-370 DC 12V 60RPM` + Front Castor)

### Mechanical Wheel Layout (3-Point Differential Drive)
```text
             [ FRONT: 1x Passive Swivel Castor Wheel + HC-SR04 Ultrasonic Sensor ]
              /                                                                 \
             |                          ROBOT CHASSIS                            |
             |                        (Center of Mass)                           |
              \                                                                 /
    [LEFT REAR WHEEL] ══ (GA25-370 12V 60RPM)         (GA25-370 12V 60RPM) ══ [RIGHT REAR WHEEL]
       └─ ZK-5AD Motor A (OUT1/OUT2)                      └─ ZK-5AD Motor B (OUT3/OUT4)
```

### `ZK-5AD` Pin-by-Pin Wiring & Logic Table (`config/robot_config.json` → `base_zk5ad`)

| ZK-5AD Terminal / Pin | Connect To | Polarity / Note |
| :--- | :--- | :--- |
| **`VCC`** (Power Screw Terminal) | **12V Battery `+`** (after fuse & switch) | Supports `3V–14V` DC, `5A` continuous per channel |
| **`GND`** (Power Screw Terminal) | **12V Battery `-` + Star Common GND** | High-current return |
| **`D0`** (Control Pin) | **Pi Pin 32 (`GPIO 12`)** | Left Rear Motor Forward PWM (`0..100 Hz`) |
| **`D1`** (Control Pin) | **Pi Pin 29 (`GPIO 5`)** | Left Rear Motor Reverse PWM (`0..100 Hz`) |
| **`D2`** (Control Pin) | **Pi Pin 33 (`GPIO 13`)** | Right Rear Motor Forward PWM (`0..100 Hz`) |
| **`D3`** (Control Pin) | **Pi Pin 31 (`GPIO 6`)** | Right Rear Motor Reverse PWM (`0..100 Hz`) |
| **`GND`** (Control Header) | **Pi Pin 34 (`GND`)** | Logic reference ground |
| **`MOTOR A` (`+` / `-`)** | **Left Rear `GA25-370 12V 60RPM` Motor** (2 power leads) | If Left wheel spins backward on Forward command, swap Motor A's two wires |
| **`MOTOR B` (`+` / `-`)** | **Right Rear `GA25-370 12V 60RPM` Motor** (2 power leads) | If Right wheel spins backward on Forward command, swap Motor B's two wires |

> **GA25-370 Encoder Note:** If your `GA25-370 12V 60RPM` motors have a 6-pin rear encoder pigtail, use ONLY the two outer thick motor-power leads (**Red = M+**, **White/Black = M-**) on `ZK-5AD`. Leave the 4 encoder signal wires unconnected (timed/feedback calibration is tuned via `forward_2ft_ms: 2600`, `turn_90deg_ms: 820`, `default_speed: 0.85` in `config/robot_config.json`).

**ZK-5AD Control Truth Table (Enforced in C++ `MotorDriverL298N.cpp`):**
- **Forward:** `D0 = PWM`, `D1 = LOW` | `D2 = PWM`, `D3 = LOW` (auto-blocked if `HC-SR04 < 35 cm`)
- **Backward:** `D0 = LOW`, `D1 = PWM` | `D2 = LOW`, `D3 = PWM`
- **Spot Turn Left (90°):** `D0 = LOW`, `D1 = PWM` | `D2 = PWM`, `D3 = LOW`
- **Spot Turn Right (90°):** `D0 = PWM`, `D1 = LOW` | `D2 = LOW`, `D3 = PWM`
- **Coast / Safe Stop:** `D0 = LOW`, `D1 = LOW`, `D2 = LOW`, `D3 = LOW`

---

## 4. PCA9685 16-Channel PWM Controller — Neck (Connected Now) & Arms (6 Servos Total)

```text
  Raspberry Pi 4B (40-Pin Header)              PCA9685 Module (I2C Address 0x40 @ 60 Hz)
  ┌─────────────────────────┐                 ┌─────────────────────────────────────────┐
  │ Pin 1  (3.3V)  ─────────┼─────────────────┼─► VCC                                   │
  │ Pin 3  (GPIO2 / SDA) ───┼─────────────────┼─► SDA                                   │
  │ Pin 5  (GPIO3 / SCL) ───┼─────────────────┼─► SCL                                   │
  │ Pin 6  (GND)   ─────────┼────────┬────────┼─► GND                                   │
  └─────────────────────────┘        │        │                                         │
                                     │        │   [Green Power Screw Terminal Block]    │
  External 5V 6A UBEC / Buck #2      │        │                                         │
  ┌─────────────────────────┐        │        │   V+  ◄── +5V (Servo Buck ONLY!)        │
  │ +5V Out ────────────────┼────────┼────────┼──┘                                      │
  │ GND     ────────────────┴────────┴────────┼──► GND                                  │
  └───────────────────────────────────────────┴─────────────────────────────────────────┘
```

Standard servo wire colors: **Brown/Black = `GND`** (bottom pin), **Red = `V+`** (middle pin), **Orange/Yellow = `PWM`** (top pin).

| PCA9685 Channel | Joint | Function & Angle Limits (`config/robot_config.json`) | Assembly Status |
| :--- | :--- | :--- | :--- |
| **`CH 0`** | **Neck Pan** | Left / Right tracking (`35°–145°`, center `90°`, `pan_invert: true`) | **Connected Now** |
| **`CH 1`** | **Neck Tilt** | Up / Down tracking (`35°–95°`, center `62°`, `tilt_invert: true`) | **Connected Now** |
| **`CH 2`** | **Left Shoulder** | Left arm raise/lower (`10°–160°`, neutral `20°`) | Body Assembly |
| **`CH 3`** | **Left Elbow** | Left forearm bend (`10°–120°`, neutral `15°`) | Body Assembly |
| **`CH 4`** | **Right Shoulder** | Right arm raise/lower (`20°–170°`, neutral `160°`) | Body Assembly |
| **`CH 5`** | **Right Elbow** | Right forearm bend (`60°–170°`, neutral `165°`) | Body Assembly |
| `CH 6–15` | Spare | Future expansion (gripper / waist) | Unused |

---

## 5. Front `HC-SR04` Ultrasonic Obstacle Sensor + Level Shifter

```text
  Raspberry Pi 4B               4-Ch Level Shifter             HC-SR04 Ultrasonic
  ┌──────────────────┐         ┌──────────────────┐          ┌──────────────────┐
  │ Pin 17 (3.3V) ───┼─────────┼─► LV        HV ◄─┼────┬─────┼─► VCC (+5V)      │
  │ Pin 4  (5V) ─────┼────┬────┼──────────────────┼────┘     │                  │
  │ Pin 20 (GND) ────┼────┼────┼─► GND      GND ◄─┼──────────┼─► GND            │
  │ Pin 16 (GPIO23) ─┼────┼────┼─► LV1      HV1 ──┼──────────┼─► TRIG           │
  │ Pin 18 (GPIO24) ◄┼────┼────┼── LV2 ◄─── HV2 ◄─┼──────────┼── ECHO (5V out)  │
  └──────────────────┘    └────┴──────────────────┘          └──────────────────┘
   (Always tie Pi 5V Pin 4 directly to HV, NEVER feed 5V ECHO straight into GPIO24!)
```

- Automatically halts forward base motion whenever an obstacle is closer than **`35.0 cm`** (`stop_distance_cm` in `config/robot_config.json`).

---

## 6. External `HC-05` Bluetooth SPP Module (Android Mobile App)

> UART hardware is pre-enabled on Raspberry Pi (`/dev/serial0` @ `9600` baud) with Linux serial console disabled in `/boot/firmware/cmdline.txt`. Standard `HC-05` modules run `3.3V` TTL UART logic on `TXD`/`RXD` even when `VCC` is powered from `5V` (via their onboard `3.3V` LDO), so **Pi `GPIO 14/15` (`3.3V`) wire directly without dropping `TXD` to `2.2V`** (add a `330Ω` series safety resistor if desired; only use `LV3/HV3` on the level shifter if a probe shows your specific breakout outputs `5V` idle on `TXD`).

```text
  Raspberry Pi 4B                                         HC-05 Module
  ┌─────────────────────────┐                           ┌────────────┐
  │ Pin 2  (5V) ────────────┼──────────────────────────►│ VCC        │
  │ Pin 14 (GND) ───────────┼──────────────────────────►│ GND        │
  │ Pin 8  (GPIO14 / TXD0) ─┼──────────────────────────►│ RXD (3.3V) │
  │ Pin 10 (GPIO15 / RXD0) ◄┼───────────────────────────│ TXD (3.3V) │
  └─────────────────────────┘                           └────────────┘
```
- Pair `HC-05` on Android (default PIN `1234` or `0000`) and open **`Ninja Robot Controller`** (`android-app/`) for 360° joystick driving, gestures (`Hello`, `Namaste`, `Wow`), neck gimbal control, face enrollment, and TTS speech.

---

## 7. USB Camera, Microphone, Speaker & Dual Displays

| Device | Raspberry Pi 4B Port | Software Interface | Notes |
| :--- | :--- | :--- | :--- |
| **Head USB Camera + Built-in Mic** (`EMEET SmartCam C950`) | **USB 3.0 (Blue Port)** or USB 2.0 | `/dev/video0` (`MJPG 640×480 @ 30fps`) + ALSA USB capture | **Connected Now** — tracks faces, gestures, & hands-free voice (`DSP` noise suppression) |
| **Speaker** | **3.5mm Audio Jack** (or USB/HDMI speaker) | ALSA playback (`default` / `Headphones`) | Feed external powered mini-amp / speaker |
| **4" Face Display (`800×480` HDMI LCD)** | **Micro-HDMI 0 (`HDMI-A-1`)** + `5V` USB power | Qt6 `FaceWindow` (animated eyes, gaze & lip-sync) | Mounted in robot head; auto-placed fullscreen when 2 monitors detected |
| **7" Chest Display (Touch Console)** | **DSI Ribbon (`DSI-1`)** or **Micro-HDMI 1 (`HDMI-A-2`)** + `5V` power | Qt6 `ChestDashboard` (vision preview, drive pad, AI chat) | Single-screen bench mode opens dashboard automatically with `Face Display` toggle |

---

## 8. Bench & Post-Wiring Verification Commands

Run each individual hardware check from `/home/roboroid/Ninja_Robot`:

```bash
# 1. Confirm PCA9685 is visible on I2C bus 1 at address 0x40
i2cdetect -y 1

# 2. Check Raspberry Pi power health (must return throttled=0x0)
vcgencmd get_throttled

# 3. Sweep both Neck servos (CH0 Pan + CH1 Tilt)
./build/ninja_robot_calib neck /home/roboroid/Ninja_Robot

# 4. Test Arm servos (CH2-CH5: Hello & Namaste) after mounting arms
./build/ninja_robot_calib arms /home/roboroid/Ninja_Robot

# 5. Live HC-SR04 Ultrasonic distance test
./build/ninja_robot_calib ultrasonic /home/roboroid/Ninja_Robot

# 6. Check Edge TTS voice + Together AI LLM connectivity
./build/ninja_robot_calib tts /home/roboroid/Ninja_Robot
./build/ninja_robot_calib llm /home/roboroid/Ninja_Robot

# 7. Check GPIO line ownership (ZK-5AD + HC-SR04) while Ninja Robot is running
gpioinfo -c /dev/gpiochip0 | grep ninja
```

---

## 9. Full Robot Assembly & Setup Checklist (Current vs Final Build)

| Component | Current Bench Status | What Remains for Full Body Assembly |
| :--- | :--- | :--- |
| **Raspberry Pi 4B + 64 GB SD + Display (`DSI-1`)** | **Active & Running** (Tailscale VPN + NoMachine Free Remote Desktop active; `tailscale set --accept-dns=false` keeps Together AI & Edge TTS DNS fast) | Plug `4"` `800×480` HDMI screen into `HDMI-A-1` when mounted in head (auto-splits Face + Chest UI) |
| **Head USB Camera + Mic (`EMEET SmartCam C950`)** | **Connected & Active** (`/dev/video0`, USB ALSA mic) | Mount pinhole/USB cam neatly inside head bezel |
| **Neck 2-Axis (`PCA9685` `CH0 Pan` + `CH1 Tilt`)** | **Wired & Tracking Live** (`3.3V` logic + external `5V` servo rail) | Fine-tune mechanical zero offsets in `config/robot_config.json` if head horn shifts |
| **Speaker (`3.5mm` / `HDMI`)** | **Ready** (ALSA output + Microsoft Neural Female voice) | Mount chest/head speaker to `3.5mm` powered amp |
| **4 Arm Servos (`PCA9685` `CH2–CH5`)** | **Software Ready** (auto-activated via `PCA9685 0x40`) | Plug left/right shoulder & elbow servo leads into `CH2–CH5`, feed `5V 6A` UBEC to `V+`, verify min/max bounds with `./build/ninja_robot_calib arms` |
| **Base Drive (`ZK-5AD` + `2× GA25-370 12V 60RPM` + Front Castor)** | **Software & GPIO Ready** (`GPIO 12, 5, 13, 6`) | Wire 12V battery → `ZK-5AD` `VCC/GND`, rear left/right `GA25-370` power leads to `MOTOR A/B`, verify direction (swap +/- pair if reversed) & tune `forward_2ft_ms` / `turn_90deg_ms` |
| **Front Obstacle Guard (`HC-SR04` + Level Shifter)** | **Software & GPIO Ready** (`GPIO 23, 24`) | Wire `HC-SR04` through `3.3V ↔ 5V` level shifter on front skirt (`< 35 cm` auto-stops forward motion); verify with `./build/ninja_robot_calib ultrasonic` |
| **Bluetooth SPP (`HC-05`) & Single Android App** | **UART + APK Source + Wi-Fi PWA Ready** (`/dev/serial0` + `:8080`) | Wire `HC-05` to Pins `2, 8, 10, 14`; install Android app (`android-app/`) or Wi-Fi PWA (`http://<pi-ip>:8080/`) and test 360° joystick + gestures |
