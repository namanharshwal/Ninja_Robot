#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

class AudioCapture {
public:
    explicit AudioCapture(const RobotConfig& cfg);
    ~AudioCapture();

    AudioCapture(const AudioCapture&) = delete;
    AudioCapture& operator=(const AudioCapture&) = delete;

    bool start();
    void stop();

    void set_muted(bool muted);
    bool is_muted() const { return muted_.load(); }
    bool is_speech_active() const { return speech_active_.load(); }
    double current_rms() const { return current_rms_.load(); }
    std::string active_device() const { return resolved_device_; }

    void set_utterance_callback(std::function<void(std::vector<uint8_t> wav_data)> cb) {
        on_utterance_ = std::move(cb);
    }

private:
    void capture_loop();
    std::string detect_capture_device() const;
    static std::vector<uint8_t> encode_wav(const std::vector<int16_t>& samples, int sample_rate);

    const RobotConfig& cfg_;
    std::string resolved_device_;
    std::atomic<bool> running_{false};
    std::atomic<bool> muted_{false};
    std::atomic<bool> speech_active_{false};
    std::atomic<double> current_rms_{0.0};
    std::thread worker_;
    std::function<void(std::vector<uint8_t>)> on_utterance_;
};

}  // namespace ninja_robot
