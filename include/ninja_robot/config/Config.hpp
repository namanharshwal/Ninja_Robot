#pragma once

#include <string>
#include <vector>

namespace ninja_robot {

struct ServoLimits {
    double min_deg = 10.0;
    double max_deg = 170.0;
};

struct RobotConfig {
    // Identity & AI
    std::string robot_name = "Anushka";
    std::vector<std::string> wake_aliases = {"anushka", "anu", "ninja", "robot"};
    int silence_timeout_sec = 180;
    int face_absence_timeout_sec = 45;
    int face_greeting_cooldown_sec = 120;
    bool wake_word_required_when_idle = false;
    std::string language_hint = "hi-IN";

    // Together AI & Edge TTS
    std::string together_api_key;
    std::string together_chat_model = "Qwen/Qwen3.8-Flash";
    std::string together_stt_model = "openai/whisper-large-v3";
    std::string tts_voice = "hi-IN-SwaraNeural";
    std::string tts_voice_en = "en-IN-NeerjaExpressiveNeural";
    std::string tts_rate = "+0%";
    std::string tts_pitch = "+0Hz";

    // Camera
    int camera_index = 0;
    int camera_width = 640;
    int camera_height = 480;
    int camera_fps = 30;
    bool camera_flip_h = false;

    // Vision
    std::string yunet_model = "models/face_detection_yunet_2023mar.onnx";
    std::string sface_model = "models/face_recognition_sface_2021dec.onnx";
    std::string palm_model = "models/palm_detection_mediapipe_2023feb.onnx";
    std::string handpose_model = "models/handpose_estimation_mediapipe_2023feb.onnx";
    std::string faces_db_path = "data/faces/faces.json";
    float face_score_threshold = 0.72f;
    float sface_cosine_threshold = 0.34f;
    int gesture_interval_frames = 3;
    int gesture_hold_frames = 5;
    int gesture_cooldown_ms = 3800;

    // PCA9685
    std::string i2c_device = "/dev/i2c-1";
    int i2c_address = 0x40;
    int pwm_freq_hz = 60;
    int servo_min_us = 500;
    int servo_max_us = 2500;

    // Neck (2 servos)
    int pan_channel = 0;
    int tilt_channel = 1;
    double pan_center_deg = 90.0;
    double pan_min_deg = 35.0;
    double pan_max_deg = 145.0;
    bool pan_invert = true;
    double tilt_center_deg = 90.0;
    double tilt_min_deg = 55.0;
    double tilt_max_deg = 125.0;
    bool tilt_invert = true;
    double kp_pan = 145.0;
    double kd_pan = 8.5;
    double kp_tilt = 155.0;
    double kd_tilt = 8.0;
    double neck_deadband = 0.008;
    double max_slew_deg_per_sec = 650.0;
    double idle_recenter_sec = 6.0;
    bool scan_when_idle = true;
    double scan_after_sec = 2.0;

    // Arms (4 servos)
    int left_shoulder_channel = 2;
    int left_elbow_channel = 3;
    int right_shoulder_channel = 4;
    int right_elbow_channel = 5;
    double neutral_left_shoulder = 20.0;
    double neutral_left_elbow = 15.0;
    double neutral_right_shoulder = 160.0;
    double neutral_right_elbow = 165.0;
    ServoLimits left_shoulder_limits{10.0, 160.0};
    ServoLimits left_elbow_limits{10.0, 120.0};
    ServoLimits right_shoulder_limits{20.0, 170.0};
    ServoLimits right_elbow_limits{60.0, 170.0};

    // Base Motor Drive (ZK-5AD Dual-Channel 5A 4-pin PWM default, or L298N 6-pin)
    // Driven by 2x rear GA25-370 DC 12V 60RPM geared motors + 1x front castor wheel
    std::string gpio_chip = "/dev/gpiochip0";
    std::string motor_driver_type = "zk5ad";
    unsigned int zk5ad_d0_pin = 12;   // Left Rear Motor Fwd PWM (Physical Pin 32)
    unsigned int zk5ad_d1_pin = 5;    // Left Rear Motor Rev PWM (Physical Pin 29)
    unsigned int zk5ad_d2_pin = 13;   // Right Rear Motor Fwd PWM (Physical Pin 33)
    unsigned int zk5ad_d3_pin = 6;    // Right Rear Motor Rev PWM (Physical Pin 31)
    unsigned int l298n_ena_pin = 12;
    unsigned int l298n_in1_pin = 5;
    unsigned int l298n_in2_pin = 6;
    unsigned int l298n_enb_pin = 13;
    unsigned int l298n_in3_pin = 20;
    unsigned int l298n_in4_pin = 21;
    int forward_2ft_ms = 2600;
    int turn_90deg_ms = 820;
    double base_default_speed = 0.85;
    int deadman_timeout_ms = 600;

    // Ultrasonic HC-SR04
    unsigned int ultrasonic_trig_pin = 23;
    unsigned int ultrasonic_echo_pin = 24;
    double stop_distance_cm = 35.0;
    int ultrasonic_poll_ms = 80;

    // Bluetooth HC-05
    std::string hc05_serial_device = "/dev/serial0";
    int hc05_baud_rate = 9600;

    // Audio
    std::string audio_capture_device = "auto";
    std::string audio_playback_device = "default";
    int sample_rate = 16000;
    double vad_rms_threshold = 0.011;
    int vad_silence_ms = 380;
    int max_utterance_ms = 12000;
    std::string tts_cache_dir = "data/tts_cache";

    // Autonomy & Obstacle-Avoidance Patrol
    bool autonomous_default = true;
    bool patrol_default = false;
    double patrol_speed = 0.55;
    double patrol_avoid_cm = 45.0;
    int patrol_turn_ms = 720;

    // UI & Network
    bool auto_dual_display = true;
    int http_port = 8080;

    std::string project_root = ".";
};

RobotConfig load_config(const std::string& project_root);
std::string resolve_path(const std::string& project_root, const std::string& relative_or_abs);

}  // namespace ninja_robot
