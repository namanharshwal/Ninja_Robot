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
   - **Smart Idle & Continuous Dialogue:** Continuously monitors ALSA microphone locally with DSP noise suppression (`180 Hz–3800 Hz`); wakes via name (`Anushka` / `नाम`), hand gesture, or new face arrival without repeat re-greeting loops; auto-sleeps after configured silence (`silence_timeout_sec`) or when recognized user leaves camera view.
   - **Together AI Pipeline:** `openai/whisper-large-v3` STT + streaming `Qwen/Qwen3.8-Flash` (`enable_thinking: false`, IPv4-pinned HTTP/2 Keep-Alive SSE with automatic retry) for human-like bilingual Hindi/Hinglish/English dialogue & motion intent extraction.
   - **Pure C++ Microsoft Female Neural Voice (`EdgeTTSClient`):** Direct OpenSSL TLS WebSocket client with v2 `Sec-MS-GEC` auth (`hi-IN-SwaraNeural` / `en-IN-NeerjaExpressiveNeural`), `libmpg123` decoding, ALSA playback, disk phrase caching, and real-time mouth lip-sync + speaking arm micro-gestures.
3. **Full Hardware Abstraction (Current Bench + Complete Robot Build):**
   - **Active Now:** USB Camera (`/dev/video0`, MJPG 640×480), USB Mic, Speaker, `PCA9685` I2C 2-axis Neck (`CH0`, `CH1`).
   - **Ready for Full Robot Assembly:** `PCA9685` 4 Arm Servos (`CH2–CH5`), **`ZK-5AD` Dual-Channel 5A DC Motor Driver** driving **`2× GA25-370 DC 12V 60RPM` rear wheels + 1× front castor wheel** (`4`-pin PWM `D0..D3` via `libgpiod v2`), Front `HC-SR04` Ultrasonic obstacle auto-stop, `HC-05` Bluetooth SPP UART bridge (`/dev/serial0`), Dual-HDMI Face (`4"`) + Chest (`7"`) UI. Every unattached driver cleanly drops into standby/simulation mode so the robot runs flawlessly on the bench today.
4. **Single Controller App — Autonomous + Manual Control:**
   - **Unified Autonomous Engine (`AutonomousController`):** Toggle smoothly between **`AUTONOMOUS` mode** (hands-free face tracking, auto voice greeting, AI conversation, and optional **`Auto Patrol`** obstacle-avoiding roaming that pauses whenever a person appears or talks) and **`MANUAL` mode**.
   - **Native Android App (`android-app/`):** Single 4-tab Kotlin app over **`HC-05` Classic Bluetooth SPP** OR **Wi-Fi (`:8080`)** with live camera preview, 360° joystick, `2ft`/`90°` step pad, autonomous/patrol toggles, AI voice Q&A + live transcript, arm gestures, neck control, and face enrollment/deletion.
   - **Instant Mobile Web / PWA App (`http://<pi-ip>:8080/`):** Built directly into `ControlServer` (`web/index.html`) — open in Chrome on Android and tap **"Add to Home Screen"** for instant zero-compile single-app control over Wi-Fi!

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

*(Note: If using Tailscale VPN, run `sudo tailscale set --accept-dns=false` so MagicDNS does not delay Together AI / Edge TTS lookups. If viewing the Pi desktop remotely via NoMachine over Tailscale, use the X11 desktop session `sudo raspi-config nonint do_wayland W1` with `EnableEGLCapture 0` in `/usr/NX/etc/node.cfg`.)*

---

## Using the Single Controller App (Mobile PWA + Native Android App)

### Option A — Instant Android Mobile App via Wi-Fi (Zero Compile Needed Today)
Open Chrome on your Android phone (on the same Wi-Fi/hotspot as the Raspberry Pi) and visit:
`http://<pi-ip>:8080/`  
Tap Chrome menu **`⋮` → Add to Home screen** to install **Anushka Robot** directly as a full-screen single control app (`AUTONOMOUS` / `MANUAL`, `Auto Patrol`, live camera preview, 360° joystick, step moves, neck & arms, AI Q&A, face enrollment).

### Option B — Native Android App (`android-app/`, Bluetooth HC-05 + Wi-Fi)
Open `android-app/` in **Android Studio** (or build via Gradle on a PC/Mac with Android SDK 34 + JDK 17):
```bash
cd android-app
./gradlew assembleDebug
```
Install the generated APK on your phone, pair **`HC-05`** in Android Bluetooth Settings (default PIN `1234` or `0000`), tap **BT HC-05**, or enter your Pi's IP and tap **Wi-Fi**.

---

## Repository Structure
- `include/ninja_robot/` & `src/` — C++17 modular robotics engine & Qt6 dual/single-screen GUI
- `config/robot_config.json` — Servo channels/limits, PID gains, VAD/vision thresholds, GPIO pinout
- `docs/WIRING_GUIDE.md` — Exact Raspberry Pi 4B wiring for PCA9685, ZK-5AD (`2× GA25-370` rear wheels + castor), HC-SR04, HC-05, Power & Displays
- `docs/API_PROTOCOL.md` — Bluetooth SPP & Wi-Fi HTTP/JSON specification
- `scripts/` — Setup, model download, hardware self-test, and systemd unit
- `android-app/` — Native Kotlin Android controller application
