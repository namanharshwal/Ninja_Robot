#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "ninja_robot/ai/TogetherClient.hpp"
#include "ninja_robot/audio/AudioCapture.hpp"
#include "ninja_robot/audio/AudioPlayer.hpp"
#include "ninja_robot/audio/EdgeTTSClient.hpp"
#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/ArmGestureController.hpp"
#include "ninja_robot/hardware/MotorDriverL298N.hpp"
#include "ninja_robot/hardware/NeckController.hpp"

namespace ninja_robot {

enum class RobotState {
    Idle,
    ActiveListening,
    Thinking,
    Speaking
};

std::string robot_state_to_string(RobotState st);

struct TranscriptEntry {
    std::string speaker;
    std::string text;
};

class ConversationManager {
public:
    ConversationManager(const RobotConfig& cfg,
                        AudioCapture& capture,
                        AudioPlayer& player,
                        EdgeTTSClient& tts,
                        TogetherClient& llm,
                        ArmGestureController& arms,
                        MotorDriverL298N& base,
                        NeckController& neck);
    ~ConversationManager();

    void start();
    void stop();

    // Vision callbacks
    void on_face_observation(bool any_face_visible, const std::string& recognized_name);
    void on_hand_gesture(const std::string& gesture_label);
    void set_autonomous_wakeup(bool enabled) { autonomous_wakeup_.store(enabled); }
    bool is_autonomous_wakeup() const { return autonomous_wakeup_.load(); }

    // Audio / Remote triggers
    void submit_utterance_wav(std::vector<uint8_t> wav);
    void submit_text_prompt(const std::string& text);
    void speak_text_async(const std::string& text, bool trigger_gesture = false);
    void force_wake(bool active);
    void stop_speaking();

    RobotState state() const { return state_.load(); }
    std::string active_user() const;
    std::vector<TranscriptEntry> recent_transcript() const;

    void set_amplitude_callback(std::function<void(double)> cb) { on_amp_ = std::move(cb); }
    void set_state_callback(std::function<void(RobotState, const std::string&)> cb) {
        on_state_ = std::move(cb);
    }
    void set_enroll_face_callback(std::function<std::pair<bool, std::string>(const std::string&)> cb) {
        on_enroll_face_ = std::move(cb);
    }
    void set_action_callback(std::function<void(const std::string& type, double a, double b, const std::string& text)> cb) {
        on_action_ = std::move(cb);
    }
    void set_situation_provider(std::function<std::string()> fn) {
        situation_fn_ = std::move(fn);
    }

private:
    struct TaskItem {
        enum class Kind { UtteranceWav, TextPrompt, SpeakOnly, Greeting };
        Kind kind = Kind::SpeakOnly;
        std::vector<uint8_t> wav;
        std::string text;
        bool gesture_hello = false;
    };

    void worker_loop();
    void timer_loop();
    void set_state(RobotState s, const std::string& user = "");
    void execute_commands(const std::vector<std::string>& cmds);
    bool match_wake_word(const std::string& text, std::string& out_remainder) const;
    bool try_fast_local_command(const std::string& text, std::string& out_ack, std::string& out_lang);
    void push_transcript(const std::string& speaker, const std::string& text);
    void speak_blocking(const std::string& text, const std::string& lang_code = "");
    std::string build_user_memory_summary(const std::string& user_name) const;
    void load_profiles();
    void save_profiles() const;
    void record_turn_memory(const std::string& user_name, const std::string& u_msg,
                            const std::string& a_msg, const std::string& lang);

    struct PersonProfile {
        std::string name;
        std::string preferred_lang;
        int visits = 0;
        std::vector<std::string> facts;
        std::vector<ChatMessage> recent_history;
    };

    const RobotConfig& cfg_;
    AudioCapture& capture_;
    AudioPlayer& player_;
    EdgeTTSClient& tts_;
    TogetherClient& llm_;
    ArmGestureController& arms_;
    MotorDriverL298N& base_;
    NeckController& neck_;

    std::atomic<RobotState> state_{RobotState::Idle};
    std::atomic<bool> running_{false};
    std::atomic<bool> autonomous_wakeup_{true};
    std::atomic<bool> face_triggered_session_{false};
    std::atomic<bool> any_face_visible_{false};

    mutable std::mutex state_mu_;
    std::string active_user_;
    std::string preferred_lang_;
    bool awaiting_name_ = false;
    std::chrono::steady_clock::time_point last_activity_;
    std::chrono::steady_clock::time_point last_face_seen_;
    std::chrono::steady_clock::time_point last_known_face_at_;
    std::chrono::steady_clock::time_point unknown_face_since_{};
    bool tracking_unknown_ = false;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_greeted_;
    std::unordered_map<std::string, PersonProfile> profiles_;

    std::vector<ChatMessage> history_;
    std::vector<TranscriptEntry> transcript_;

    std::mutex q_mu_;
    std::condition_variable q_cv_;
    std::deque<TaskItem> queue_;

    std::thread worker_;
    std::thread timer_worker_;

    std::function<void(double)> on_amp_;
    std::function<void(RobotState, const std::string&)> on_state_;
    std::function<std::pair<bool, std::string>(const std::string&)> on_enroll_face_;
    std::function<void(const std::string&, double, double, const std::string&)> on_action_;
    std::function<std::string()> situation_fn_;
};

}  // namespace ninja_robot
