#include "ninja_robot/ai/ConversationManager.hpp"

#include <algorithm>
#include <cctype>
#include <iostream>

namespace ninja_robot {
namespace {

std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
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
      last_face_seen_(std::chrono::steady_clock::now()) {}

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

void ConversationManager::on_face_observation(bool any_face_visible, const std::string& recognized_name) {
    const auto now = std::chrono::steady_clock::now();
    const bool was_visible = any_face_visible_.exchange(any_face_visible);
    if (any_face_visible) {
        std::lock_guard<std::mutex> lock(state_mu_);
        last_face_seen_ = now;
    }

    if (!any_face_visible) return;

    const std::string key = recognized_name.empty() ? "__visitor__" : recognized_name;
    bool should_greet = false;
    std::string greet_text;
    {
        std::lock_guard<std::mutex> lock(state_mu_);
        auto it = last_greeted_.find(key);
        const bool cooled_down =
            (it == last_greeted_.end()) ||
            (std::chrono::duration_cast<std::chrono::seconds>(now - it->second).count() >=
             cfg_.face_greeting_cooldown_sec);
        const bool first_or_new_arrival = !was_visible || !recognized_name.empty() || it == last_greeted_.end();

        if (state_.load() == RobotState::Idle && cooled_down && first_or_new_arrival) {
            last_greeted_[key] = now;
            active_user_ = recognized_name;
            last_activity_ = now;
            face_triggered_session_.store(true);
            should_greet = true;
            if (!recognized_name.empty()) {
                greet_text = "Welcome " + recognized_name + " ji, main aapki kya help kar sakti hoon?";
            } else {
                greet_text = "Namaste! Main " + cfg_.robot_name +
                             " hoon. Boliye, main aapki kya help kar sakti hoon?";
            }
        } else if (state_.load() == RobotState::ActiveListening && active_user_.empty() &&
                   !recognized_name.empty()) {
            active_user_ = recognized_name;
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
    if (gesture_label == "open_palm") {
        arms_.trigger_gesture(ArmGesture::Hello);
        if (state_.load() == RobotState::Idle) {
            force_wake(true);
            speak_text_async("Hello! Main " + cfg_.robot_name + " hoon. Boliye main aapki kya madad karoon?", false);
        }
    } else if (gesture_label == "victory") {
        arms_.trigger_gesture(ArmGesture::Wow);
    } else if (gesture_label == "thumbs_up") {
        arms_.trigger_gesture(ArmGesture::Namaste);
        if (state_.load() == RobotState::Idle) {
            force_wake(true);
            speak_text_async("Namaste! Main aapki seva ke liye taiyaar hoon.", false);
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
    std::lock_guard<std::mutex> lock(q_mu_);
    if (queue_.size() >= 4) queue_.pop_front();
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

bool ConversationManager::try_fast_local_command(const std::string& text, std::string& out_ack) {
    const std::string low = to_lower_ascii(text);

    auto has_any = [&](std::initializer_list<const char*> keys) {
        for (const char* k : keys) {
            if (low.find(k) != std::string::npos || text.find(k) != std::string::npos) return true;
        }
        return false;
    };

    if (has_any({"stop moving", "emergency stop", "ruk jao", "रुक जाओ"})) {
        base_.emergency_stop();
        out_ack = "Ji, main ruk gayi hoon.";
        return true;
    }
    if (has_any({"move forward", "go forward", "aage chalo", "aage badho", "आगे चलो", "आगे बढ़ो"})) {
        base_.command_move_forward();
        out_ack = "Theek hai, main aage badh rahi hoon.";
        return true;
    }
    if (has_any({"move backward", "go back", "peeche jao", "piche jao", "पीछे जाओ"})) {
        base_.command_move_backward();
        out_ack = "Theek hai, main peeche ja rahi hoon.";
        return true;
    }
    if (has_any({"move left", "turn left", "baayein", "bayein", "लेफ्ट"})) {
        base_.command_turn_left_90();
        out_ack = "Ji, baayein mud rahi hoon.";
        return true;
    }
    if (has_any({"move right", "turn right", "daayein", "dayein", "राइट"})) {
        base_.command_turn_right_90();
        out_ack = "Ji, daayein mud rahi hoon.";
        return true;
    }
    if (has_any({"namaste", "salute", "नमस्ते"})) {
        arms_.trigger_gesture(ArmGesture::Namaste);
        out_ack = "Namaste! Aapse milkar bahut khushi hui.";
        return true;
    }
    return false;
}

void ConversationManager::execute_commands(const std::vector<std::string>& cmds) {
    for (const auto& c : cmds) {
        if (c == "MOVE_FORWARD") base_.command_move_forward();
        else if (c == "MOVE_BACKWARD") base_.command_move_backward();
        else if (c == "MOVE_LEFT") base_.command_turn_left_90();
        else if (c == "MOVE_RIGHT") base_.command_turn_right_90();
        else if (c == "STOP") base_.emergency_stop();
        else if (c == "GESTURE_HELLO") arms_.trigger_gesture(ArmGesture::Hello);
        else if (c == "GESTURE_NAMASTE") arms_.trigger_gesture(ArmGesture::Namaste);
        else if (c == "GESTURE_WOW") arms_.trigger_gesture(ArmGesture::Wow);
    }
}

void ConversationManager::speak_blocking(const std::string& text) {
    if (text.empty()) return;
    set_state(RobotState::Speaking);
    push_transcript(cfg_.robot_name, text);

    std::vector<uint8_t> mp3;
    std::string err;
    if (!tts_.synthesize_mp3(text, mp3, err, true)) {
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
        }

        const RobotState cur = state_.load();
        if (cur == RobotState::Idle) {
            std::string remainder;
            if (!match_wake_word(user_text, remainder)) {
                // Ignore ambient room speech when idle
                continue;
            }
            face_triggered_session_.store(false);
            set_state(RobotState::ActiveListening);
            {
                std::lock_guard<std::mutex> lock(state_mu_);
                last_activity_ = std::chrono::steady_clock::now();
            }
            if (remainder.size() < 4) {
                arms_.trigger_gesture(ArmGesture::Hello);
                speak_blocking("Haan ji, boliye! Main " + cfg_.robot_name + " sun rahi hoon.");
                continue;
            }
        }

        push_transcript("User", user_text);
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            last_activity_ = std::chrono::steady_clock::now();
        }

        std::string fast_ack;
        if (try_fast_local_command(user_text, fast_ack)) {
            speak_blocking(fast_ack);
            continue;
        }

        set_state(RobotState::Thinking);
        std::vector<ChatMessage> hist_copy;
        std::string u_name;
        {
            std::lock_guard<std::mutex> lock(state_mu_);
            hist_copy = history_;
            u_name = active_user_;
        }

        std::string reply;
        std::vector<std::string> cmds;
        std::string chat_err;
        if (!llm_.chat_reply(hist_copy, u_name, user_text, reply, cmds, chat_err)) {
            std::cerr << "[TogetherChat] Error: " << chat_err << "\n";
            set_state(RobotState::ActiveListening);
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(state_mu_);
            history_.push_back({"user", user_text});
            history_.push_back({"assistant", reply});
            while (history_.size() > 12) {
                history_.erase(history_.begin(), history_.begin() + 2);
            }
        }

        execute_commands(cmds);
        speak_blocking(reply);
    }
}

void ConversationManager::timer_loop() {
    while (running_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        if (state_.load() != RobotState::ActiveListening) continue;
        if (capture_.is_speech_active() || player_.is_playing()) continue;

        const auto now = std::chrono::steady_clock::now();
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
            }
            set_state(RobotState::Idle, "");
            std::cout << "[Conversation] Session ended -> IDLE\n";
        }
    }
}

}  // namespace ninja_robot
