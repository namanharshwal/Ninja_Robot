# Client Hardware & Functional Requirements Summary

Derived from client hardware walkthrough (`VID-20261201-WA0026.mp4`) and engineering specification session (`Rajkumar Sir Robotic Engineer Lab 2026-12-01 20-51-49.m4a`):

1. **Compute:** Raspberry Pi 4 Model B (4 GB RAM, 32–64 GB microSD, Debian 13 / Raspberry Pi OS, no ROS/LiDAR overhead).
2. **Vision & Tracking (`OpenCV` + `ONNX` in C++):**
   - Human/face detection driving 2-axis neck servos (`Pan` + `Tilt` via `PCA9685`) to follow people continuously.
   - Face recognition for known people only (no animal/generic object detection): triggers automatic wakeup and personalized greeting (*"Welcome Rajkumar ji, main aapki kya help kar sakti hoon?"*), and ends listening when the person leaves camera view.
   - Hand gesture control via head USB camera (`Open Palm`, `Thumbs Up`, `Victory`, `Fist`, `Point Left/Right`).
3. **Conversational Voice (`Together AI` + `Microsoft Female Neural Voice`):**
   - Natural human-like Hindi/Hinglish/English dialogue powered by Together AI (`Qwen/Qwen3.8-Flash` + `openai/whisper-large-v3`).
   - Microsoft Edge female neural speech synthesis (`hi-IN-SwaraNeural` / `en-IN-NeerjaExpressiveNeural`).
   - Wake-word trigger (`Anushka` or configured name) optionally gated when idle (`wake_word_required_when_idle`); multi-turn continuous conversation with adaptive short/detailed answers, auto-sleeps after configured silence (`silence_timeout_sec`, e.g., `30–180s`) or face absence without spam re-greeting.
4. **Actuation & Safety:**
   - **6 Servo Motors (`PCA9685`):** 2 neck (`CH0–1`) + 4 arm (`CH2–5`: shoulder & elbow per arm) supporting `Hello`, `Namaste/Salute`, `Wow`, and subtle natural speaking gestures.
   - **2 Base DC Motors (`ZK-5AD` Dual-Channel 5A Driver + `2× GA25-370 DC 12V 60RPM` Rear Wheels + 1× Front Castor Wheel):** Voice-commanded `move forward` (~2 ft), `move backward`, `move left` (90°), `move right` (90°), plus 360° joystick drive.
   - **Front Ultrasonic Sensor (`HC-SR04` via 3.3V/5V level shifter):** Stops forward movement on obstacle detection (`< 35 cm`).
5. **Dual Displays & Android Mobile App:**
   - **4" HDMI Face Display (`800x480`):** Expressive animated eyes, gaze tracking, and lip-sync mouth.
   - **7" Chest Display:** Touch control dashboard, face enrollment, telemetry, and school presentation console (auto-tiles or toggles when only 1 dev screen is connected).
   - **Mobile App (`android-app/`):** Connects via external **`HC-05` Bluetooth SPP UART module** (and optional Wi-Fi HTTP API `:8080`) for 360° driving, gestures, neck control, TTS, and face management.
