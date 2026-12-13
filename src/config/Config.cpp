#include "ninja_robot/config/Config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unordered_map>

#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace ninja_robot {
namespace {

std::string trim(const std::string& s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
        ++start;
    }
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        --end;
    }
    return s.substr(start, end - start);
}

std::unordered_map<std::string, std::string> parse_dotenv(const std::string& path) {
    std::unordered_map<std::string, std::string> env_map;
    std::ifstream in(path);
    if (!in.is_open()) {
        return env_map;
    }
    std::string line;
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = trim(line.substr(0, eq));
        std::string val = trim(line.substr(eq + 1));
        if (val.size() >= 2 && ((val.front() == '"' && val.back() == '"') ||
                                (val.front() == '\'' && val.back() == '\''))) {
            val = val.substr(1, val.size() - 2);
        }
        env_map[key] = val;
    }
    return env_map;
}

std::vector<std::string> split_csv(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) {
        item = trim(item);
        if (!item.empty()) {
            std::transform(item.begin(), item.end(), item.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            out.push_back(item);
        }
    }
    return out;
}

}  // namespace

std::string resolve_path(const std::string& project_root, const std::string& relative_or_abs) {
    fs::path p(relative_or_abs);
    if (p.is_absolute()) {
        return p.string();
    }
    return (fs::path(project_root) / p).lexically_normal().string();
}

RobotConfig load_config(const std::string& project_root) {
    RobotConfig cfg;
    cfg.project_root = fs::canonical(fs::path(project_root)).string();

    const std::string json_path = resolve_path(cfg.project_root, "config/robot_config.json");
    if (std::ifstream in(json_path); in.is_open()) {
        try {
            nlohmann::json j;
            in >> j;

            if (j.contains("robot")) {
                auto& r = j["robot"];
                cfg.robot_name = r.value("name", cfg.robot_name);
                if (r.contains("wake_aliases") && r["wake_aliases"].is_array()) {
                    cfg.wake_aliases.clear();
                    for (const auto& a : r["wake_aliases"]) {
                        std::string s = a.get<std::string>();
                        std::transform(s.begin(), s.end(), s.begin(),
                                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        cfg.wake_aliases.push_back(s);
                    }
                }
                cfg.silence_timeout_sec = r.value("silence_timeout_sec", cfg.silence_timeout_sec);
                cfg.face_absence_timeout_sec = r.value("face_absence_timeout_sec", cfg.face_absence_timeout_sec);
                cfg.face_greeting_cooldown_sec = r.value("face_greeting_cooldown_sec", cfg.face_greeting_cooldown_sec);
                cfg.wake_word_required_when_idle = r.value("wake_word_required_when_idle", cfg.wake_word_required_when_idle);
                cfg.language_hint = r.value("language_hint", cfg.language_hint);
            }

            if (j.contains("camera")) {
                auto& c = j["camera"];
                cfg.camera_index = c.value("device_index", cfg.camera_index);
                cfg.camera_width = c.value("width", cfg.camera_width);
                cfg.camera_height = c.value("height", cfg.camera_height);
                cfg.camera_fps = c.value("fps", cfg.camera_fps);
                cfg.camera_flip_h = c.value("flip_horizontal", cfg.camera_flip_h);
            }

            if (j.contains("vision")) {
                auto& v = j["vision"];
                cfg.yunet_model = v.value("yunet_model", cfg.yunet_model);
                cfg.sface_model = v.value("sface_model", cfg.sface_model);
                cfg.palm_model = v.value("palm_model", cfg.palm_model);
                cfg.handpose_model = v.value("handpose_model", cfg.handpose_model);
                cfg.faces_db_path = v.value("faces_db_path", cfg.faces_db_path);
                cfg.face_score_threshold = v.value("face_score_threshold", cfg.face_score_threshold);
                cfg.sface_cosine_threshold = v.value("sface_cosine_threshold", cfg.sface_cosine_threshold);
                cfg.gesture_interval_frames = v.value("gesture_interval_frames", cfg.gesture_interval_frames);
                cfg.gesture_hold_frames = v.value("gesture_hold_frames", cfg.gesture_hold_frames);
                cfg.gesture_cooldown_ms = v.value("gesture_cooldown_ms", cfg.gesture_cooldown_ms);
            }

            if (j.contains("pca9685")) {
                auto& p = j["pca9685"];
                cfg.i2c_device = p.value("i2c_device", cfg.i2c_device);
                cfg.i2c_address = p.value("i2c_address", cfg.i2c_address);
                cfg.pwm_freq_hz = p.value("pwm_freq_hz", cfg.pwm_freq_hz);
                cfg.servo_min_us = p.value("servo_min_us", cfg.servo_min_us);
                cfg.servo_max_us = p.value("servo_max_us", cfg.servo_max_us);
            }

            if (j.contains("neck")) {
                auto& n = j["neck"];
                cfg.pan_channel = n.value("pan_channel", cfg.pan_channel);
                cfg.tilt_channel = n.value("tilt_channel", cfg.tilt_channel);
                cfg.pan_center_deg = n.value("pan_center_deg", cfg.pan_center_deg);
                cfg.pan_min_deg = n.value("pan_min_deg", cfg.pan_min_deg);
                cfg.pan_max_deg = n.value("pan_max_deg", cfg.pan_max_deg);
                cfg.pan_invert = n.value("pan_invert", cfg.pan_invert);
                cfg.tilt_center_deg = n.value("tilt_center_deg", cfg.tilt_center_deg);
                cfg.tilt_min_deg = n.value("tilt_min_deg", cfg.tilt_min_deg);
                cfg.tilt_max_deg = n.value("tilt_max_deg", cfg.tilt_max_deg);
                cfg.tilt_invert = n.value("tilt_invert", cfg.tilt_invert);
                cfg.kp_pan = n.value("kp_pan", cfg.kp_pan);
                cfg.kd_pan = n.value("kd_pan", cfg.kd_pan);
                cfg.kp_tilt = n.value("kp_tilt", cfg.kp_tilt);
                cfg.kd_tilt = n.value("kd_tilt", cfg.kd_tilt);
                cfg.neck_deadband = n.value("deadband", cfg.neck_deadband);
                cfg.max_slew_deg_per_sec = n.value("max_slew_deg_per_sec", cfg.max_slew_deg_per_sec);
                cfg.idle_recenter_sec = n.value("idle_recenter_sec", cfg.idle_recenter_sec);
                cfg.scan_when_idle = n.value("scan_when_idle", cfg.scan_when_idle);
                cfg.scan_after_sec = n.value("scan_after_sec", cfg.scan_after_sec);
            }

            if (j.contains("arms")) {
                auto& a = j["arms"];
                cfg.left_shoulder_channel = a.value("left_shoulder_channel", cfg.left_shoulder_channel);
                cfg.left_elbow_channel = a.value("left_elbow_channel", cfg.left_elbow_channel);
                cfg.right_shoulder_channel = a.value("right_shoulder_channel", cfg.right_shoulder_channel);
                cfg.right_elbow_channel = a.value("right_elbow_channel", cfg.right_elbow_channel);
                if (a.contains("neutral")) {
                    auto& neu = a["neutral"];
                    cfg.neutral_left_shoulder = neu.value("left_shoulder", cfg.neutral_left_shoulder);
                    cfg.neutral_left_elbow = neu.value("left_elbow", cfg.neutral_left_elbow);
                    cfg.neutral_right_shoulder = neu.value("right_shoulder", cfg.neutral_right_shoulder);
                    cfg.neutral_right_elbow = neu.value("right_elbow", cfg.neutral_right_elbow);
                }
                if (a.contains("limits")) {
                    auto& lim = a["limits"];
                    cfg.left_shoulder_limits = {lim.value("left_shoulder_min", 10.0), lim.value("left_shoulder_max", 160.0)};
                    cfg.left_elbow_limits = {lim.value("left_elbow_min", 10.0), lim.value("left_elbow_max", 120.0)};
                    cfg.right_shoulder_limits = {lim.value("right_shoulder_min", 20.0), lim.value("right_shoulder_max", 170.0)};
                    cfg.right_elbow_limits = {lim.value("right_elbow_min", 60.0), lim.value("right_elbow_max", 170.0)};
                }
            }

            auto parse_base_cfg = [&](const nlohmann::json& b) {
                cfg.gpio_chip = b.value("gpio_chip", cfg.gpio_chip);
                cfg.motor_driver_type = b.value("driver_type", cfg.motor_driver_type);
                std::transform(cfg.motor_driver_type.begin(), cfg.motor_driver_type.end(),
                               cfg.motor_driver_type.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                cfg.zk5ad_d0_pin = b.value("d0_pin", cfg.zk5ad_d0_pin);
                cfg.zk5ad_d1_pin = b.value("d1_pin", cfg.zk5ad_d1_pin);
                cfg.zk5ad_d2_pin = b.value("d2_pin", cfg.zk5ad_d2_pin);
                cfg.zk5ad_d3_pin = b.value("d3_pin", cfg.zk5ad_d3_pin);
                cfg.l298n_ena_pin = b.value("ena_pin", cfg.l298n_ena_pin);
                cfg.l298n_in1_pin = b.value("in1_pin", cfg.l298n_in1_pin);
                cfg.l298n_in2_pin = b.value("in2_pin", cfg.l298n_in2_pin);
                cfg.l298n_enb_pin = b.value("enb_pin", cfg.l298n_enb_pin);
                cfg.l298n_in3_pin = b.value("in3_pin", cfg.l298n_in3_pin);
                cfg.l298n_in4_pin = b.value("in4_pin", cfg.l298n_in4_pin);
                cfg.forward_2ft_ms = b.value("forward_2ft_ms", cfg.forward_2ft_ms);
                cfg.turn_90deg_ms = b.value("turn_90deg_ms", cfg.turn_90deg_ms);
                cfg.base_default_speed = b.value("default_speed", cfg.base_default_speed);
                cfg.deadman_timeout_ms = b.value("deadman_timeout_ms", cfg.deadman_timeout_ms);
            };
            if (j.contains("base_l298n")) {
                cfg.motor_driver_type = "l298n";
                parse_base_cfg(j["base_l298n"]);
            }
            if (j.contains("base_zk5ad")) {
                cfg.motor_driver_type = "zk5ad";
                parse_base_cfg(j["base_zk5ad"]);
            }

            if (j.contains("ultrasonic")) {
                auto& u = j["ultrasonic"];
                cfg.ultrasonic_trig_pin = u.value("trig_pin", cfg.ultrasonic_trig_pin);
                cfg.ultrasonic_echo_pin = u.value("echo_pin", cfg.ultrasonic_echo_pin);
                cfg.stop_distance_cm = u.value("stop_distance_cm", cfg.stop_distance_cm);
                cfg.ultrasonic_poll_ms = u.value("poll_interval_ms", cfg.ultrasonic_poll_ms);
            }

            if (j.contains("bluetooth")) {
                auto& bt = j["bluetooth"];
                cfg.hc05_serial_device = bt.value("serial_device", cfg.hc05_serial_device);
                cfg.hc05_baud_rate = bt.value("baud_rate", cfg.hc05_baud_rate);
            }

            if (j.contains("audio")) {
                auto& au = j["audio"];
                cfg.sample_rate = au.value("sample_rate", cfg.sample_rate);
                cfg.vad_rms_threshold = au.value("vad_rms_threshold", cfg.vad_rms_threshold);
                cfg.vad_silence_ms = au.value("vad_silence_ms", cfg.vad_silence_ms);
                cfg.max_utterance_ms = au.value("max_utterance_ms", cfg.max_utterance_ms);
                cfg.tts_cache_dir = au.value("tts_cache_dir", cfg.tts_cache_dir);
            }

            if (j.contains("autonomous")) {
                auto& au = j["autonomous"];
                cfg.autonomous_default = au.value("autonomous_default", cfg.autonomous_default);
                cfg.patrol_default = au.value("patrol_default", cfg.patrol_default);
                cfg.patrol_speed = au.value("patrol_speed", cfg.patrol_speed);
                cfg.patrol_avoid_cm = au.value("patrol_avoid_cm", cfg.patrol_avoid_cm);
                cfg.patrol_turn_ms = au.value("patrol_turn_ms", cfg.patrol_turn_ms);
            }

            if (j.contains("ui")) {
                cfg.auto_dual_display = j["ui"].value("auto_dual_display", cfg.auto_dual_display);
                cfg.http_port = j["ui"].value("http_port", cfg.http_port);
            }
        } catch (const std::exception& ex) {
            std::cerr << "[Config] Failed parsing " << json_path << ": " << ex.what() << "\n";
        }
    }

    auto env_file = parse_dotenv(resolve_path(cfg.project_root, ".env"));
    auto get_env = [&](const char* key) -> std::string {
        if (const char* p = std::getenv(key); p && *p) {
            return std::string(p);
        }
        auto it = env_file.find(key);
        return (it != env_file.end()) ? it->second : "";
    };

    if (auto v = get_env("TOGETHER_API_KEY"); !v.empty()) cfg.together_api_key = v;
    if (auto v = get_env("TOGETHER_CHAT_MODEL"); !v.empty()) cfg.together_chat_model = v;
    if (auto v = get_env("TOGETHER_STT_MODEL"); !v.empty()) cfg.together_stt_model = v;
    if (auto v = get_env("ROBOT_NAME"); !v.empty()) cfg.robot_name = v;
    if (auto v = get_env("WAKE_ALIASES"); !v.empty()) cfg.wake_aliases = split_csv(v);
    if (auto v = get_env("TTS_VOICE"); !v.empty()) cfg.tts_voice = v;
    if (auto v = get_env("TTS_VOICE_EN"); !v.empty()) cfg.tts_voice_en = v;
    if (auto v = get_env("TTS_RATE"); !v.empty()) cfg.tts_rate = v;
    if (auto v = get_env("TTS_PITCH"); !v.empty()) cfg.tts_pitch = v;
    if (auto v = get_env("AUDIO_CAPTURE_DEVICE"); !v.empty()) cfg.audio_capture_device = v;
    if (auto v = get_env("AUDIO_PLAYBACK_DEVICE"); !v.empty()) cfg.audio_playback_device = v;
    if (auto v = get_env("CAMERA_INDEX"); !v.empty()) cfg.camera_index = std::stoi(v);
    if (auto v = get_env("HTTP_PORT"); !v.empty()) cfg.http_port = std::stoi(v);
    if (auto v = get_env("HC05_SERIAL_DEVICE"); !v.empty()) cfg.hc05_serial_device = v;
    if (auto v = get_env("HC05_BAUD"); !v.empty()) cfg.hc05_baud_rate = std::stoi(v);

    cfg.yunet_model = resolve_path(cfg.project_root, cfg.yunet_model);
    cfg.sface_model = resolve_path(cfg.project_root, cfg.sface_model);
    cfg.palm_model = resolve_path(cfg.project_root, cfg.palm_model);
    cfg.handpose_model = resolve_path(cfg.project_root, cfg.handpose_model);
    cfg.faces_db_path = resolve_path(cfg.project_root, cfg.faces_db_path);
    cfg.tts_cache_dir = resolve_path(cfg.project_root, cfg.tts_cache_dir);

    return cfg;
}

}  // namespace ninja_robot
