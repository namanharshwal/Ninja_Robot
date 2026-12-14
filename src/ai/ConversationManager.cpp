#include "ninja_robot/ai/ConversationManager.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace ninja_robot {
namespace {

std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool contains_devanagari(const std::string& s) {
    for (size_t i = 0; i + 2 < s.size(); ++i) {
        const auto b0 = static_cast<unsigned char>(s[i]);
        const auto b1 = static_cast<unsigned char>(s[i + 1]);
        const auto b2 = static_cast<unsigned char>(s[i + 2]);
        if (b0 == 0xE0 && (b1 == 0xA4 || b1 == 0xA5) && b2 >= 0x80 && b2 <= 0xBF) {
            return true;
        }
    }
    return false;
}

std::string detect_user_lang_signal(const std::string& text) {
    if (contains_devanagari(text)) return "hi";
    const std::string low = to_lower_ascii(text);
    for (const char* k : {"speak in hindi", "talk in hindi", "switch to hindi", "hindi mein",
                          "hindi me", "hindi bolo", "in hindi", "hindi language", "hindi please"}) {
        if (low.find(k) != std::string::npos) return "hi";
    }
    for (const char* k : {"speak in english", "talk in english", "switch to english", "english mein",
                          "english me", "english bolo", "in english", "english language", "english please"}) {
        if (low.find(k) != std::string::npos) return "en";
    }
    for (const char* kw : {"namaste", "namaskar", "kaise", "kaisi", "kya", "batao", "bataiye",
                           "samjhao", "chalo", "ruk", "mera", "aap", "tum", "haan", "nahi",
                           "accha", "kyun", "kitna", "kahaan", "kahan"}) {
        auto p = low.find(kw);
        if (p != std::string::npos) {
            const bool left_ok = (p == 0 || !std::isalpha(static_cast<unsigned char>(low[p - 1])));
            const size_t end_p = p + std::strlen(kw);
            const bool right_ok = (end_p >= low.size() || !std::isalpha(static_cast<unsigned char>(low[end_p])));
            if (left_ok && right_ok) return "hi";
        }
    }
    int ascii_alpha = 0;
    for (unsigned char c : text) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')) ++ascii_alpha;
    }
    if (ascii_alpha >= 4) return "en";
    return "";
}

}  // namespace

std::string robot_state_to_string(RobotState st) {
    switch (st) {
        case RobotState::Idle: return "IDLE";
        case RobotState::ActiveListening: return "LISTENING";
        case RobotState::Thinking: return "THINKING";
        case RobotState::Speaking: return "SPEAKING";
        default: return "IDLE";
    }
}

ConversationManager::ConversationManager(const RobotConfig& cfg,
                                         AudioCapture& capture,
                                         AudioPlayer& player,
                                         EdgeTTSClient& tts,
                                         TogetherClient& llm,
                                         ArmGestureController& arms,
                                         MotorDriverL298N& base,
                                         NeckController& neck)
    : cfg_(cfg),
      capture_(capture),
      player_(player),
      tts_(tts),
      llm_(llm),
      arms_(arms),
      base_(base),
      neck_(neck),
      last_activity_(std::chrono::steady_clock::now()),
      last_face_seen_(std::chrono::steady_clock::now()),
      last_known_face_at_(std::chrono::steady_clock::now() - std::chrono::seconds(30)) {
    load_profiles();
}

ConversationManager::~ConversationManager() {
    stop();
}

void ConversationManager::start() {
    if (running_.load()) return;
    running_.store(true);
    worker_ = std::thread(&ConversationManager::worker_loop, this);
    timer_worker_ = std::thread(&ConversationManager::timer_loop, this);
}

void ConversationManager::stop() {
    running_.store(false);
    player_.stop_playback();
    q_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    if (timer_worker_.joinable()) timer_worker_.join();
}

void ConversationManager::set_state(RobotState s, const std::string& user) {
    state_.store(s);
    std::string current_u;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (!user.empty() || s == RobotState::Idle) {
            active_user_ = user;
        }
        current_u = active_user_;
    }
    if (on_state_) on_state_(s, current_u);
}

std::string ConversationManager::active_user() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return active_user_;
}

std::vector<TranscriptEntry> ConversationManager::recent_transcript() const {
    std::lock_guard<std::mutex> lock(state_mu_);
    return transcript_;
}

void ConversationManager::push_transcript(const std::string& speaker, const std::string& text) {
    std::lock_guard<std::mutex> lock(state_mu_);
    transcript_.push_back({speaker, text});
    if (transcript_.size() > 30) {
        transcript_.erase(transcript_.begin());
    }
}

void ConversationManager::load_profiles() {
    const std::string path = resolve_path(cfg_.project_root, "data/faces/profiles.json");
    if (!fs::exists(path)) return;
    try {
        std::ifstream in(path);
        nlohmann::json j;
        in >> j;
        if (!j.is_object()) return;
        for (auto& [key, val] : j.items()) {
            PersonProfile p;
            p.name = val.value("name", key);
            p.preferred_lang = val.value("preferred_lang", "");
            p.visits = val.value("visits", 0);
            p.facts = val.value("facts", std::vector<std::string>{});
            if (val.contains("recent_history") && val["recent_history"].is_array()) {
                for (const auto& m : val["recent_history"]) {
                    p.recent_history.push_back({m.value("role", "user"), m.value("content", "")});
                }
            }
            profiles_[to_lower_ascii(p.name)] = std::move(p);
        }
        std::cout << "[Memory] Loaded " << profiles_.size() << " person profile(s)\n";
    } catch (const std::exception& ex) {
        std::cerr << "[Memory] Failed loading profiles: " << ex.what() << "\n";
    }
}

void ConversationManager::save_profiles() const {
    try {
        const fs::path path(resolve_path(cfg_.project_root, "data/faces/profiles.json"));
        fs::create_directories(path.parent_path());
        nlohmann::json j = nlohmann::json::object();
        for (const auto& [k, p] : profiles_) {
            nlohmann::json hist = nlohmann::json::array();
            for (const auto& m : p.recent_history) {
                hist.push_back({{"role", m.role}, {"content", m.content}});
            }
            j[k] = {
                {"name", p.name},
                {"preferred_lang", p.preferred_lang},
                {"visits", p.visits},
                {"facts", p.facts},
                {"recent_history", hist}
            };
        }
        std::ofstream out(path);
        out << j.dump(2);
    } catch (const std::exception& ex) {
        std::cerr << "[Memory] Failed saving profiles: " << ex.what() << "\n";
    }
}

std::string ConversationManager::build_user_memory_summary(const std::string& user_name) const {
    if (user_name.empty()) return "";
    auto it = profiles_.find(to_lower_ascii(user_name));
    if (it == profiles_.end()) return "";
    const auto& p = it->second;
    std::string out = "Visits=" + std::to_string(std::max(1, p.visits));
    if (!p.facts.empty()) {
        out += "; Remembered=";
        for (size_t i = 0; i < p.facts.size(); ++i) {
            if (i > 0) out += " | ";
            out += p.facts[i];
        }
    }
    return out;
}

void ConversationManager::record_turn_memory(const std::string& user_name, const std::string& u_msg,
                                               const std::string& a_msg, const std::string& lang) {
    if (user_name.empty()) return;
    const std::string key = to_lower_ascii(user_name);
    auto& p = profiles_[key];
    p.name = user_name;
    if (!lang.empty()) p.preferred_lang = lang;
    p.recent_history.push_back({"user", u_msg});
    p.recent_history.push_back({"assistant", a_msg});
    while (p.recent_history.size() > 8) {
        p.recent_history.erase(p.recent_history.begin(), p.recent_history.begin() + 2);
    }
    save_profiles();
}

void ConversationManager::on_face_observation(bool any_face_visible, const std::string& recognized_name) {
    const auto now = std::chrono::steady_clock::now();
    const bool was_visible = any_face_visible_.exchange(any_face_visible);
    if (any_face_visible) {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_face_seen_ = now;
        if (!recognized_name.empty()) {
            last_known_face_at_ = now;
            tracking_unknown_ = false;
        }
    } else {
        std::lock_guard<std::mutex> lock(state_mu_);
        tracking_unknown_ = false;
    }

    if (!any_face_visible || !autonomous_wakeup_.load()) return;

    const std::string key = recognized_name.empty() ? "__visitor__" : recognized_name;
    bool should_greet = false;
    std::string greet_text;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        if (recognized_name.empty()) {
            // Do not mistake transient recognition drops of a known person for an unknown visitor
            const long since_known_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_known_face_at_).count();
            if (since_known_ms < 6000) {
                return;
            }
            if (!tracking_unknown_) {
                tracking_unknown_ = true;
                unknown_face_since_ = now;
                return;
            }
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - unknown_face_since_).count() < 700) {
                return;
            }
        }

        auto it = last_greeted_.find(key);
        const long min_cooldown =
            std::max<long>(recognized_name.empty() ? 600 : 300, cfg_.face_greeting_cooldown_sec);
        const bool cooled_down =
            (it == last_greeted_.end()) ||
            (std::chrono::duration_cast<std::chrono::seconds>(now - it->second).count() >= min_cooldown);
        const bool first_or_new_arrival = !was_visible || (it == last_greeted_.end());

        if (state_.load() == RobotState::Idle && cooled_down && first_or_new_arrival) {
            last_greeted_[key] = now;
            active_user_ = recognized_name;
            last_activity_ = now;
            face_triggered_session_.store(true);
            should_greet = true;
            if (!recognized_name.empty()) {
                awaiting_name_ = false;
                auto& prof = profiles_[to_lower_ascii(recognized_name)];
                prof.name = recognized_name;
                prof.visits += 1;
                if (!prof.preferred_lang.empty()) preferred_lang_ = prof.preferred_lang;
                if (history_.empty() && !prof.recent_history.empty()) {
                    history_ = prof.recent_history;
                }
                save_profiles();
                if (preferred_lang_ == "en") {
                    greet_text = "Welcome back, " + recognized_name + "! Great to see you again. What can I help you with?";
                } else {
                    greet_text = "नमस्ते " + recognized_name + " जी! फिर से मिलकर बहुत खुशी हुई। बताइए, मैं आपकी क्या मदद कर सकती हूँ?";
                }
            } else {
                awaiting_name_ = true;
                greet_text = "नमस्ते! मैं " + cfg_.robot_name +
                             " हूँ। आपका नाम क्या है, ताकि मैं आपको पहचान कर याद रख सकूँ?";
            }
        } else if (active_user_.empty() && !recognized_name.empty()) {
            active_user_ = recognized_name;
            awaiting_name_ = false;
            auto& prof = profiles_[to_lower_ascii(recognized_name)];
            prof.name = recognized_name;
            if (!prof.preferred_lang.empty() && preferred_lang_.empty()) {
                preferred_lang_ = prof.preferred_lang;
            }
            if (history_.empty() && !prof.recent_history.empty()) {
                history_ = prof.recent_history;
            }
        }
    }

    if (should_greet) {
        set_state(RobotState::ActiveListening, recognized_name);
        std::lock_guard<std::mutex> ql(q_mu_);
        TaskItem item;
        item.kind = TaskItem::Kind::Greeting;
        item.text = std::move(greet_text);
        item.gesture_hello = true;
        queue_.push_back(std::move(item));
        q_cv_.notify_one();
    }
}

void ConversationManager::on_hand_gesture(const std::string& gesture_label) {
    if (!autonomous_wakeup_.load() && gesture_label != "fist") return;
    if (gesture_label == "open_palm") {
        arms_.trigger_gesture(ArmGesture::Hello);
        if (state_.load() == RobotState::Idle) {
            force_wake(true);
            speak_text_async("Hello! I am " + cfg_.robot_name + ". How can I help you today?", false);
        }
    } else if (gesture_label == "victory") {
        arms_.trigger_gesture(ArmGesture::Wow);
    } else if (gesture_label == "thumbs_up") {
        arms_.trigger_gesture(ArmGesture::Namaste);
        if (state_.load() == RobotState::Idle) {
            force_wake(true);
            speak_text_async("नमस्ते! मैं आपकी मदद करने के लिए तैयार हूँ।", false);
        }
    } else if (gesture_label == "fist") {
        base_.emergency_stop();
        stop_speaking();
    } else if (gesture_label == "point_left") {
        neck_.nudge(12.0, 0.0);
    } else if (gesture_label == "point_right") {
        neck_.nudge(-12.0, 0.0);
    }
}

void ConversationManager::submit_utterance_wav(std::vector<uint8_t> wav) {
    {
        std::lock_guard<std::mutex> sl(state_mu_);
        const auto now = std::chrono::steady_clock::now();
        last_activity_ = now;
        last_face_seen_ = now;
    }
    std::lock_guard<std::mutex> lock(q_mu_);
    // Drop superseded audio captures so the robot always responds immediately to the latest speech
    queue_.erase(
        std::remove_if(queue_.begin(), queue_.end(),
                       [](const TaskItem& it) { return it.kind == TaskItem::Kind::UtteranceWav; }),
        queue_.end());
    TaskItem item;
    item.kind = TaskItem::Kind::UtteranceWav;
    item.wav = std::move(wav);
    queue_.push_back(std::move(item));
    q_cv_.notify_one();
}

void ConversationManager::submit_text_prompt(const std::string& text) {
    if (text.empty()) return;
    force_wake(true);
    std::lock_guard<std::mutex> lock(q_mu_);
    TaskItem item;
    item.kind = TaskItem::Kind::TextPrompt;
    item.text = text;
    queue_.push_back(std::move(item));
    q_cv_.notify_one();
}

void ConversationManager::speak_text_async(const std::string& text, bool trigger_gesture) {
    if (text.empty()) return;
    std::lock_guard<std::mutex> lock(q_mu_);
    TaskItem item;
    item.kind = TaskItem::Kind::SpeakOnly;
    item.text = text;
    item.gesture_hello = trigger_gesture;
    queue_.push_back(std::move(item));
    q_cv_.notify_one();
}

void ConversationManager::force_wake(bool active) {
    std::lock_guard<std::mutex> lock(state_mu_);
    last_activity_ = std::chrono::steady_clock::now();
    face_triggered_session_.store(false);
    if (active) {
        state_.store(RobotState::ActiveListening);
        if (on_state_) on_state_(RobotState::ActiveListening, active_user_);
    } else {
        active_user_.clear();
        preferred_lang_.clear();
        awaiting_name_ = false;
        history_.clear();
        state_.store(RobotState::Idle);
        if (on_state_) on_state_(RobotState::Idle, "");
    }
}

void ConversationManager::stop_speaking() {
    player_.stop_playback();
    arms_.set_speaking_active(false);
}

bool ConversationManager::match_wake_word(const std::string& text, std::string& out_remainder) const {
    const std::string low = to_lower_ascii(text);
    // Check Devanagari wake name too ("अनुष्का")
    if (text.find("अनुष्का") != std::string::npos || text.find("निंजा") != std::string::npos) {
        out_remainder = text;
        return true;
    }

    for (const auto& alias : cfg_.wake_aliases) {
        auto pos = low.find(alias);
        if (pos != std::string::npos) {
            out_remainder = text.substr(pos + alias.size());
            while (!out_remainder.empty() &&
                   (std::isspace(static_cast<unsigned char>(out_remainder.front())) ||
                    out_remainder.front() == ',' || out_remainder.front() == ':')) {
                out_remainder.erase(out_remainder.begin());
            }
            return true;
        }
    }
    return false;
}

bool ConversationManager::try_fast_local_command(const std::string& text, std::string& out_ack,
                                                 std::string& out_lang) {
    const std::string low = to_lower_ascii(text);
    std::string clean_low = low;
    while (!clean_low.empty() &&
           (std::isspace(static_cast<unsigned char>(clean_low.back())) ||
            clean_low.back() == '.' || clean_low.back() == '!' ||
            clean_low.back() == '?' || clean_low.back() == ',')) {
        clean_low.pop_back();
    }
    while (!clean_low.empty() && std::isspace(static_cast<unsigned char>(clean_low.front()))) {
        clean_low.erase(clean_low.begin());
    }

    auto has_any = [&](std::initializer_list<const char*> keys) {
        for (const char* k : keys) {
            if (low.find(k) != std::string::npos || text.find(k) != std::string::npos) return true;
        }
        return false;
    };

    if (has_any({"stop moving", "emergency stop", "ruk jao", "रुक जाओ"})) {
        base_.emergency_stop();
        out_lang = (preferred_lang_ == "en") ? "en" : "hi";
        out_ack = (out_lang == "en") ? "Stopping right away." : "जी, मैं रुक गई हूँ।";
        return true;
    }
    if (has_any({"move forward", "go forward", "aage chalo", "aage badho", "आगे चलो", "आगे बढ़ो"})) {
        base_.command_move_forward();
        out_lang = (preferred_lang_ == "en") ? "en" : "hi";
        out_ack = (out_lang == "en") ? "Okay, moving forward." : "ठीक है, मैं आगे बढ़ रही हूँ।";
        return true;
    }
    if (has_any({"move backward", "go back", "peeche jao", "piche jao", "पीछे जाओ"})) {
        base_.command_move_backward();
        out_lang = (preferred_lang_ == "en") ? "en" : "hi";
        out_ack = (out_lang == "en") ? "Okay, moving backward." : "ठीक है, मैं पीछे जा रही हूँ।";
        return true;
    }
    if (has_any({"move left", "turn left", "baayein", "bayein", "लेफ्ट"})) {
        base_.command_turn_left_90();
        out_lang = (preferred_lang_ == "en") ? "en" : "hi";
        out_ack = (out_lang == "en") ? "Turning left now." : "जी, मैं बाएँ मुड़ रही हूँ।";
        return true;
    }
    if (has_any({"move right", "turn right", "daayein", "dayein", "राइट"})) {
        base_.command_turn_right_90();
        out_lang = (preferred_lang_ == "en") ? "en" : "hi";
        out_ack = (out_lang == "en") ? "Turning right now." : "जी, मैं दाएँ मुड़ रही हूँ।";
        return true;
    }

    // Zero-LLM ultra-fast replies ONLY for pure short greetings / identity checks (<= 26 bytes)
    if (clean_low == "hi" || clean_low == "hello" || clean_low == "hey" ||
        clean_low == "hi anushka" || clean_low == "hello anushka" || clean_low == "hey anushka") {
        arms_.trigger_gesture(ArmGesture::Hello);
        out_lang = "en";
        out_ack = "Hello! Tell me how I can help you today?";
        return true;
    }
    if (clean_low == "namaste" || clean_low == "namaskar" || text == "नमस्ते" || text == "नमस्ते।") {
        arms_.trigger_gesture(ArmGesture::Namaste);
        out_lang = "hi";
        out_ack = "नमस्ते! बताइए, मैं आपकी क्या मदद कर सकती हूँ?";
        return true;
    }
    if (clean_low == "how are you" || clean_low == "how are you doing") {
        out_lang = "en";
        out_ack = "I'm doing great! What would you like to explore today?";
        return true;
    }
    if (clean_low == "kaise ho" || clean_low == "kaisi ho" || clean_low == "aap kaise ho" ||
        clean_low == "aap kaisi ho" || text == "कैसे हो" || text == "कैसी हो") {
        out_lang = "hi";
        out_ack = "मैं बिल्कुल ठीक हूँ! बताइए, आज क्या बात करें?";
        return true;
    }
    return false;
}

void ConversationManager::execute_commands(const std::vector<std::string>& cmds) {
    for (const auto& c : cmds) {
        if (c == "MOVE_FORWARD") {
            if (on_action_) on_action_("move", 0, 0, "forward");
            else base_.command_move_forward();
        } else if (c == "MOVE_BACKWARD") {
            if (on_action_) on_action_("move", 0, 0, "backward");
            else base_.command_move_backward();
        } else if (c == "MOVE_LEFT") {
            if (on_action_) on_action_("move", 0, 0, "left");
            else base_.command_turn_left_90();
        } else if (c == "MOVE_RIGHT") {
            if (on_action_) on_action_("move", 0, 0, "right");
            else base_.command_turn_right_90();
        } else if (c == "STOP") {
            if (on_action_) on_action_("stop", 0, 0, "");
            else base_.emergency_stop();
        } else if (c == "START_PATROL") {
            if (on_action_) on_action_("patrol", 1.0, 0, "");
        } else if (c == "STOP_PATROL") {
            if (on_action_) on_action_("patrol", 0.0, 0, "");
        } else if (c == "AUTONOMOUS_ON") {
            if (on_action_) on_action_("autonomous", 1.0, 0, "");
        } else if (c == "MANUAL_MODE") {
            if (on_action_) on_action_("autonomous", 0.0, 0, "");
        } else if (c == "AUTO_TRACK_ON") {
            neck_.set_auto_track(true);
        } else if (c == "AUTO_TRACK_OFF") {
            neck_.set_auto_track(false);
        } else if (c == "LOOK_LEFT") {
            neck_.set_auto_track(false);
            neck_.nudge(22.0, 0.0);
        } else if (c == "LOOK_RIGHT") {
            neck_.set_auto_track(false);
            neck_.nudge(-22.0, 0.0);
        } else if (c == "LOOK_UP") {
            neck_.set_auto_track(false);
            neck_.nudge(0.0, -14.0);
        } else if (c == "LOOK_DOWN") {
            neck_.set_auto_track(false);
            neck_.nudge(0.0, 14.0);
        } else if (c == "CENTER_NECK") {
            neck_.center();
        } else if (c == "TEST_NECK") {
            neck_.start_demo_sweep();
        } else if (c == "GESTURE_HELLO") {
            arms_.trigger_gesture(ArmGesture::Hello);
        } else if (c == "GESTURE_NAMASTE") {
            arms_.trigger_gesture(ArmGesture::Namaste);
        } else if (c == "GESTURE_WOW") {
            arms_.trigger_gesture(ArmGesture::Wow);
        } else if (c == "GESTURE_NEUTRAL") {
            arms_.trigger_gesture(ArmGesture::Neutral);
        } else if (c == "SLEEP_MODE") {
            force_wake(false);
        } else if (c.rfind("ENROLL:", 0) == 0 && on_enroll_face_) {
            std::string ename = c.substr(7);
            while (!ename.empty() && std::isspace(static_cast<unsigned char>(ename.front()))) {
                ename.erase(ename.begin());
            }
            while (!ename.empty() && std::isspace(static_cast<unsigned char>(ename.back()))) {
                ename.pop_back();
            }
            if (!ename.empty()) {
                auto [ok, msg] = on_enroll_face_(ename);
                if (ok) {
                    std::lock_guard<std::mutex> lock(state_mu_);
                    active_user_ = ename;
                    awaiting_name_ = false;
                    last_greeted_[ename] = std::chrono::steady_clock::now();
                    auto& prof = profiles_[to_lower_ascii(ename)];
                    prof.name = ename;
                    if (prof.visits == 0) prof.visits = 1;
                    save_profiles();
                    std::cout << "[FaceEnroll] Auto-enrolled lightweight identity for '" << ename << "'\n";
                } else {
                    std::cerr << "[FaceEnroll] Could not enroll '" << ename << "': " << msg << "\n";
                }
            }
        } else if (c.rfind("REMEMBER:", 0) == 0) {
            std::string fact = c.substr(9);
            while (!fact.empty() && std::isspace(static_cast<unsigned char>(fact.front()))) fact.erase(fact.begin());
            while (!fact.empty() && std::isspace(static_cast<unsigned char>(fact.back()))) fact.pop_back();
            if (!fact.empty()) {
                std::lock_guard<std::mutex> lock(state_mu_);
                if (!active_user_.empty()) {
                    auto& prof = profiles_[to_lower_ascii(active_user_)];
                    prof.name = active_user_;
                    if (std::find(prof.facts.begin(), prof.facts.end(), fact) == prof.facts.end()) {
                        prof.facts.push_back(fact);
                        while (prof.facts.size() > 8) prof.facts.erase(prof.facts.begin());
                        save_profiles();
                        std::cout << "[Memory] Saved fact for '" << active_user_ << "': " << fact << "\n";
                    }
                }
            }
        }
    }
}

void ConversationManager::speak_blocking(const std::string& text, const std::string& lang_code) {
    if (text.empty()) return;
    set_state(RobotState::Speaking);
    push_transcript(cfg_.robot_name, text);

    std::string chosen_lang = lang_code;
    if (chosen_lang.empty()) {
        if (contains_devanagari(text)) {
            chosen_lang = "hi";
        } else {
            std::lock_guard<std::mutex> lock(state_mu_);
            chosen_lang = preferred_lang_.empty() ? "en" : preferred_lang_;
        }
    }
    const std::string voice = (chosen_lang == "hi") ? cfg_.tts_voice : cfg_.tts_voice_en;
    std::cout << "[EdgeTTS] Speaking (" << voice << "): " << text << "\n";

    std::vector<uint8_t> mp3;
    std::string err;
    if (!tts_.synthesize_mp3(text, mp3, err, true, voice)) {
        std::cerr << "[EdgeTTS] Synthesis failed: " << err << "\n";
        set_state(RobotState::ActiveListening);
        return;
    }

    capture_.set_muted(true);
    arms_.set_speaking_active(true);
    player_.play_mp3_blocking(mp3, [this](double rms) {
        if (on_amp_) on_amp_(rms);
    });
    arms_.set_speaking_active(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(160));
    capture_.set_muted(false);

    {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_activity_ = std::chrono::steady_clock::now();
    }
    if (state_.load() == RobotState::Speaking) {
        set_state(RobotState::ActiveListening);
    }
}

void ConversationManager::worker_loop() {
    // Pre-warm & rank fastest Together AI and Edge TTS endpoints in parallel during startup greeting
    std::thread warmup_thread([this]() {
        std::thread t_llm([this]() { llm_.warmup(); });
        std::thread t_tts([this]() { tts_.warmup(); });
        t_llm.join();
        t_tts.join();
        auto pre_cache = [&](const std::string& phrase, const std::string& voice) {
            if (!running_.load()) return;
            std::vector<uint8_t> tmp;
            std::string err;
            (void)tts_.synthesize_mp3(phrase, tmp, err, true, voice);
        };
        pre_cache("Hello! Tell me how I can help you today?", cfg_.tts_voice_en);
        pre_cache("नमस्ते! बताइए, मैं आपकी क्या मदद कर सकती हूँ?", cfg_.tts_voice);
        pre_cache("I'm doing great! What would you like to explore today?", cfg_.tts_voice_en);
        pre_cache("मैं बिल्कुल ठीक हूँ! बताइए, आज क्या बात करें?", cfg_.tts_voice);
        pre_cache("I am Anushka, your AI humanoid assistant.", cfg_.tts_voice_en);
        pre_cache("मेरा नाम अनुष्का है, और मैं आपकी एआई रोबोट असिस्टेंट हूँ।", cfg_.tts_voice);
        pre_cache("हाँ जी, बोलिए! मैं " + cfg_.robot_name + " सुन रही हूँ।", cfg_.tts_voice);
    });

    while (running_.load()) {
        TaskItem job;
        {
            std::unique_lock<std::mutex> lock(q_mu_);
            q_cv_.wait(lock, [&] { return !running_.load() || !queue_.empty(); });
            if (!running_.load()) break;
            job = std::move(queue_.front());
            queue_.pop_front();
        }

        if (job.kind == TaskItem::Kind::Greeting) {
            arms_.trigger_gesture(ArmGesture::Hello);
            speak_blocking(job.text);
            continue;
        }
        if (job.kind == TaskItem::Kind::SpeakOnly) {
            if (job.gesture_hello) arms_.trigger_gesture(ArmGesture::Hello);
            speak_blocking(job.text);
            continue;
        }

        std::string user_text = job.text;
        if (job.kind == TaskItem::Kind::UtteranceWav) {
            std::string stt_err;
            if (!llm_.transcribe_wav(job.wav, user_text, stt_err)) {
                std::cerr << "[TogetherSTT] Error: " << stt_err << "\n";
                continue;
            }
            if (user_text.empty()) continue;
            std::cout << "[TogetherSTT] Heard: \"" << user_text << "\"\n";
        }

        const RobotState cur = state_.load();
        if (cur == RobotState::Idle) {
            std::string remainder;
            if (!match_wake_word(user_text, remainder)) {
                if (cfg_.wake_word_required_when_idle && !any_face_visible_.load()) {
                    // Ignore ambient room speech only when strict wake-word mode is enabled and no face is visible
                    continue;
                }
                remainder = user_text;
            } else if (remainder.size() < 4) {
                face_triggered_session_.store(false);
                set_state(RobotState::ActiveListening);
                {
                    std::lock_guard<std::mutex> lock(state_mu_);
                    last_activity_ = std::chrono::steady_clock::now();
                }
                arms_.trigger_gesture(ArmGesture::Hello);
                speak_blocking("हाँ जी, बोलिए! मैं " + cfg_.robot_name + " सुन रही हूँ।", "hi");
                continue;
            }
            face_triggered_session_.store(false);
            set_state(RobotState::ActiveListening);
            {
                std::lock_guard<std::mutex> lock(state_mu_);
                last_activity_ = std::chrono::steady_clock::now();
            }
        }

        push_transcript("User", user_text);
        std::string pref_lang;
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            last_activity_ = std::chrono::steady_clock::now();
            const std::string sig = detect_user_lang_signal(user_text);
            if (!sig.empty()) preferred_lang_ = sig;
            pref_lang = preferred_lang_;
        }

        std::string fast_ack;
        std::string fast_lang;
        if (try_fast_local_command(user_text, fast_ack, fast_lang)) {
            speak_blocking(fast_ack, fast_lang);
            {
                std::lock_guard<std::mutex> lock(state_mu_);
                preferred_lang_ = fast_lang;
                history_.push_back({"user", user_text});
                history_.push_back({"assistant", fast_ack});
                while (history_.size() > 24) {
                    history_.erase(history_.begin(), history_.begin() + 2);
                }
                last_activity_ = std::chrono::steady_clock::now();
            }
            continue;
        }

        set_state(RobotState::Thinking);
        std::vector<ChatMessage> hist_copy;
        std::string u_name;
        std::string u_mem;
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            hist_copy = history_;
            u_name = active_user_;
            u_mem = build_user_memory_summary(u_name);
        }

        // Stream LLM tokens -> synthesize & play Sentence 1 immediately while pre-fetching Sentence 2+
        struct SentItem { std::string text; std::string lang; };
        std::mutex pipe_mu;
        std::condition_variable pipe_cv;
        std::deque<SentItem> pipe_q;
        bool pipe_done = false;
        bool first_spoken = false;

        std::thread speak_pipe([&]() {
            auto pick_voice = [&](const std::string& txt, const std::string& lc) {
                std::string chosen = lc;
                if (chosen.empty()) {
                    chosen = contains_devanagari(txt) ? "hi" : (pref_lang.empty() ? "en" : pref_lang);
                }
                return (chosen == "hi") ? cfg_.tts_voice : cfg_.tts_voice_en;
            };
            std::future<std::vector<uint8_t>> prefetched_mp3;
            bool has_prefetched = false;

            while (running_.load()) {
                SentItem cur;
                {
                    std::unique_lock<std::mutex> lk(pipe_mu);
                    pipe_cv.wait(lk, [&] { return !running_.load() || pipe_done || !pipe_q.empty(); });
                    if (!running_.load() || (pipe_q.empty() && pipe_done)) break;
                    cur = std::move(pipe_q.front());
                    pipe_q.pop_front();
                }

                std::vector<uint8_t> mp3;
                const std::string v = pick_voice(cur.text, cur.lang);
                if (has_prefetched) {
                    mp3 = prefetched_mp3.get();
                    has_prefetched = false;
                }
                if (mp3.empty()) {
                    std::string err;
                    if (!tts_.synthesize_mp3(cur.text, mp3, err, true, v)) {
                        std::cerr << "[EdgeTTS] Synthesis failed: " << err << "\n";
                    }
                }

                // If another sentence is already waiting, synthesize it concurrently during playback!
                {
                    std::lock_guard<std::mutex> lk(pipe_mu);
                    if (!pipe_q.empty() && !has_prefetched) {
                        const SentItem nxt = pipe_q.front();
                        const std::string nv = pick_voice(nxt.text, nxt.lang);
                        prefetched_mp3 = std::async(std::launch::async, [&, nxt, nv]() {
                            std::vector<uint8_t> buf;
                            std::string err;
                            (void)tts_.synthesize_mp3(nxt.text, buf, err, true, nv);
                            return buf;
                        });
                        has_prefetched = true;
                    }
                }

                if (!mp3.empty()) {
                    if (!first_spoken) {
                        first_spoken = true;
                        set_state(RobotState::Speaking);
                    }
                    std::cout << "[EdgeTTS] Speaking (" << pick_voice(cur.text, cur.lang) << "): " << cur.text << "\n";
                    capture_.set_muted(true);
                    arms_.set_speaking_active(true);
                    player_.play_mp3_blocking(mp3, [this](double rms) {
                        if (on_amp_) on_amp_(rms);
                    });
                }
            }
            if (has_prefetched) {
                (void)prefetched_mp3.get();
            }
            arms_.set_speaking_active(false);
            if (first_spoken) {
                std::this_thread::sleep_for(std::chrono::milliseconds(160));
                capture_.set_muted(false);
                std::lock_guard<std::mutex> lock(state_mu_);
                last_activity_ = std::chrono::steady_clock::now();
            }
        });

        std::string reply;
        std::vector<std::string> cmds;
        std::string reply_lang;
        std::string chat_err;
        const std::string sit_ctx = situation_fn_ ? situation_fn_() : "";
        const bool chat_ok = llm_.chat_reply_streaming(
            hist_copy, u_name, u_mem, sit_ctx, user_text, pref_lang,
            [&](const std::string& sent, const std::string& slang) {
                std::lock_guard<std::mutex> lk(pipe_mu);
                pipe_q.push_back({sent, slang});
                pipe_cv.notify_one();
            },
            reply, cmds, reply_lang, chat_err);

        {
            std::lock_guard<std::mutex> lk(pipe_mu);
            pipe_done = true;
        }
        pipe_cv.notify_one();
        if (speak_pipe.joinable()) speak_pipe.join();

        if (!chat_ok) {
            std::cerr << "[TogetherChat] Error: " << chat_err << "\n";
            if (!first_spoken) {
                if (pref_lang == "hi") {
                    speak_blocking("माफ़ कीजिए, नेटवर्क में थोड़ी दिक्कत आ गई — कृपया एक बार फिर बोलिए।", "hi");
                } else {
                    speak_blocking("Sorry, my connection blinked for a second — could you say that again?", "en");
                }
            } else {
                set_state(RobotState::ActiveListening);
            }
            continue;
        }

        if (!reply.empty()) {
            push_transcript(cfg_.robot_name, reply);
        }

        execute_commands(cmds);
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            if (!reply_lang.empty()) preferred_lang_ = reply_lang;
            history_.push_back({"user", user_text});
            history_.push_back({"assistant", reply});
            while (history_.size() > 12) {
                history_.erase(history_.begin(), history_.begin() + 2);
            }
            if (!active_user_.empty()) {
                record_turn_memory(active_user_, user_text, reply, preferred_lang_);
            }
            last_activity_ = std::chrono::steady_clock::now();
        }
        if (state_.load() == RobotState::Speaking || state_.load() == RobotState::Thinking) {
            set_state(RobotState::ActiveListening);
        }
    }
    if (warmup_thread.joinable()) warmup_thread.join();
}

void ConversationManager::timer_loop() {
    auto last_keepalive = std::chrono::steady_clock::now();
    while (running_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        const auto now = std::chrono::steady_clock::now();

        if (!player_.is_playing() && state_.load() != RobotState::Thinking &&
            std::chrono::duration_cast<std::chrono::seconds>(now - last_keepalive).count() >= 18) {
            last_keepalive = now;
            llm_.keepalive_if_idle();
        }

        if (state_.load() != RobotState::ActiveListening) continue;
        if (capture_.is_speech_active() || player_.is_playing()) continue;

        bool should_sleep = false;
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            const auto silence_sec =
                std::chrono::duration_cast<std::chrono::seconds>(now - last_activity_).count();
            const auto away_sec =
                std::chrono::duration_cast<std::chrono::seconds>(now - last_face_seen_).count();

            if (silence_sec >= cfg_.silence_timeout_sec) {
                should_sleep = true;
            } else if (face_triggered_session_.load() && !any_face_visible_.load() &&
                       away_sec >= cfg_.face_absence_timeout_sec) {
                should_sleep = true;
            }
        }

        if (should_sleep) {
            face_triggered_session_.store(false);
            {
                std::lock_guard<std::mutex> lock(state_mu_);
                history_.clear();
                active_user_.clear();
                preferred_lang_.clear();
                awaiting_name_ = false;
            }
            set_state(RobotState::Idle, "");
            std::cout << "[Conversation] Session ended -> IDLE\n";
        }
    }
}

}  // namespace ninja_robot
