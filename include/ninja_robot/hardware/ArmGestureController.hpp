#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/PCA9685.hpp"

namespace ninja_robot {

enum class ArmGesture {
    Neutral,
    Hello,
    Namaste,
    Wow,
    SpeakingPulse
};

struct ArmPose {
    double left_shoulder;
    double left_elbow;
    double right_shoulder;
    double right_elbow;
};

class ArmGestureController {
public:
    ArmGestureController(PCA9685& pca, const RobotConfig& cfg);
    ~ArmGestureController();

    void start();
    void stop();

    void trigger_gesture(ArmGesture gesture);
    void trigger_gesture_by_name(const std::string& name);
    void set_speaking_active(bool speaking);

    ArmPose current_pose() const;
    std::string active_gesture_name() const;

private:
    void worker_loop();
    void move_smooth(const ArmPose& target, int duration_ms);
    void apply_pose(const ArmPose& pose);
    ArmPose clamp_pose(const ArmPose& pose) const;

    PCA9685& pca_;
    const RobotConfig& cfg_;

    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::thread worker_;
    bool running_ = false;
    bool has_pending_ = false;
    ArmGesture pending_gesture_ = ArmGesture::Neutral;
    std::atomic<bool> speaking_{false};
    ArmPose current_;
    std::string active_name_ = "neutral";
};

}  // namespace ninja_robot
