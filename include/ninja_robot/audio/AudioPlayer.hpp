#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

class AudioPlayer {
public:
    explicit AudioPlayer(const RobotConfig& cfg);
    ~AudioPlayer();

    bool play_mp3_blocking(const std::vector<uint8_t>& mp3_data,
                           const std::function<void(double rms)>& on_amplitude = nullptr);
    void stop_playback();
    bool is_playing() const { return playing_.load(); }

private:
    const RobotConfig& cfg_;
    std::atomic<bool> playing_{false};
    std::atomic<bool> cancel_{false};
};

}  // namespace ninja_robot
