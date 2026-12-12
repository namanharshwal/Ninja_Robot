# Ninja Robot — High-Speed C++ AI Humanoid Platform (Raspberry Pi 4B)

Complete **C++17** robotics runtime + **Qt6 Dual/Single-Screen GUI** + **Native Kotlin Android Controller App** built for the **2.5 ft Humanoid Robot** on **Raspberry Pi 4B (4 GB RAM, 64 GB storage)**.

---

## Core Capabilities

1. **Real-Time Computer Vision (`OpenCV 4.10` + `ONNX`):**
   - **Human / Face Detection (`YuNet`):** ~30 FPS tracking driving the **2-axis PCA9685 Neck Servos** (`Pan` CH0, `Tilt` CH1) via smooth slew-limited PD control.
   - **Face Recognition (`SFace`):** Identifies enrolled people and triggers **automatic wakeup + personalized greeting** (*"Welcome Rajkumar ji, main aapki kya help kar sakti hoon?"*) without needing a wake word, and automatically stops listening when the person leaves.
   - **Hand Gesture Control (`MediaPipe Palm + HandPose`):**
     - `Open Palm` → **Hello** arm gesture & wake greeting
     - `Thumbs Up` → **Namaste** gesture & wake
     - `Victory` → **Wow** gesture
     - `Fist` → **Emergency Stop** (halts wheels & speech)
     - `Point Left / Right` → Nudges head pan
2. **Natural Conversational Voice (`Together AI` + `Microsoft Neural Female TTS`):**
   - **Idle Wake-Word Filter:** Continuously monitors ALSA microphone locally via RMS VAD; ignores ambient chatter until wake name (default **`Anushka`**) or known face is detected.
   - **Continuous Conversation & 30s Timeout:** Multi-turn dialogue without repeating wake word; auto-sleeps after 30s silence or when recognized user leaves camera view.
   - **Together AI Pipeline:** `openai/whisper-large-v3` STT + `Qwen/Qwen3.5-9B` (`enable_thinking: false`, ~0.87s response) with Hindi/Hinglish/English persona & motion intent extraction.
   - **Pure C++ Microsoft Female Neural Voice (`EdgeTTSClient`):** Direct OpenSSL TLS WebSocket client with v2 `Sec-MS-GEC` auth (`hi-IN-SwaraNeural` / `en-IN-NeerjaNeural`), `libmpg123` decoding, ALSA playback, disk phrase caching, and real-time mouth lip-sync + speaking arm micro-gestures.
3. **Full Hardware Abstraction (Current Bench + Future Client Parts):**
   - **Active Now:** USB Camera (`/dev/video0`), USB Mic, Speaker, `PCA9685` I2C 2-axis Neck (`CH0`, `CH1`).
   - **Ready for Client Assembly:** `PCA9685` 4 Arm Servos (`CH2–CH5`), `L298N` Differential Base (`GPIO` via `libgpiod v2`), Front `HC-SR04` Ultrasonic obstacle auto-stop, `HC-05` Bluetooth SPP UART bridge (`/dev/serial0`), Dual-HDMI Face + Chest UI. Every unattached driver cleanly drops into simulation mode so the robot runs flawlessly on the bench today.
4. **Android Controller App (`android-app/`):**
   - Connects via **`HC-05` Classic Bluetooth SPP** or **Wi-Fi (`:8080`)** for 360° virtual joystick driving, emergency stop, gestures, neck tracking, TTS speak, and live face enrollment.

---

## Quick Start on Raspberry Pi 4B

### 1. Wire `PCA9685` + Neck Servos
See the complete pin-by-pin diagrams in [docs/WIRING_GUIDE.md](docs/WIRING_GUIDE.md).

### 2. Install Dependencies, Enable I2C/UART & Compile (One Command)
```bash
sudo bash scripts/setup_pi.sh
```
*(Reboot once after first run so `/dev/i2c-1` and `/dev/serial0` initialize.)*

### 3. Configure `.env`
```bash
cp .env.example .env
chmod 600 .env
# Edit .env with your TOGETHER_API_KEY, ROBOT_NAME (e.g. Anushka), and TTS_VOICE (hi-IN-SwaraNeural)
```

### 4. Test Hardware & Run
```bash
bash scripts/test_hardware.sh
./build/ninja_robot --root /home/roboroid/Ninja_Robot
```

---

## Building the Android App
Open `android-app/` in **Android Studio** (or build via Gradle with Android SDK 34 + JDK 17):
```bash
cd android-app
./gradlew assembleDebug
```
Pair the robot's **`HC-05`** module in Android Bluetooth Settings (default PIN `1234` or `0000`), open **Ninja Robot Controller**, tap **BT (HC-05)**, or switch to **Wi-Fi** with your Pi's IP (`http://<pi-ip>:8080`).

---

## Repository Structure
- `include/ninja_robot/` & `src/` — C++17 modular robotics engine & Qt6 dual/single-screen GUI
- `config/robot_config.json` — Servo channels/limits, PID gains, VAD/vision thresholds, GPIO pinout
- `docs/WIRING_GUIDE.md` — Exact Raspberry Pi 4B wiring for PCA9685, L298N, HC-SR04, HC-05, Displays
- `docs/API_PROTOCOL.md` — Bluetooth SPP & Wi-Fi HTTP/JSON specification
- `scripts/` — Setup, model download, hardware self-test, and systemd unit
- `android-app/` — Native Kotlin Android controller application
