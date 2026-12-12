#include "ninja_robot/hardware/ArmGestureController.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace ninja_robot {

ArmGestureController::ArmGestureController(PCA9685& pca, const RobotConfig& cfg)
    : pca_(pca),
      cfg_(cfg),
      current_{cfg.neutral_left_shoulder, cfg.neutral_left_elbow,
               cfg.neutral_right_shoulder, cfg.neutral_right_elbow} {}

ArmGestureController::~ArmGestureController() {
    stop();
}

void ArmGestureController::start() {
    std::lock_guard<std::mutex> lock(mu_);
    if (running_) return;
    running_ = true;
    apply_pose(current_);
    worker_ = std::thread(&ArmGestureController::worker_loop, this);
}

void ArmGestureController::stop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        running_ = false;
        cv_.notify_all();
    }
    if (worker_.joinable()) {
        worker_.join();
    }
}

void ArmGestureController::trigger_gesture(ArmGesture gesture) {
    std::lock_guard<std::mutex> lock(mu_);
    pending_gesture_ = gesture;
    has_pending_ = true;
    cv_.notify_one();
}

void ArmGestureController::trigger_gesture_by_name(const std::string& name) {
    std::string lower = name;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lower == "hello" || lower == "wave") {
        trigger_gesture(ArmGesture::Hello);
    } else if (lower == "namaste" || lower == "salute") {
        trigger_gesture(ArmGesture::Namaste);
    } else if (lower == "wow" || lower == "excited") {
        trigger_gesture(ArmGesture::Wow);
    } else {
        trigger_gesture(ArmGesture::Neutral);
    }
}

void ArmGestureController::set_speaking_active(bool speaking) {
    speaking_.store(speaking);
    cv_.notify_one();
}

ArmPose ArmGestureController::current_pose() const {
    std::lock_guard<std::mutex> lock(mu_);
    return current_;
}

std::string ArmGestureController::active_gesture_name() const {
    std::lock_guard<std::mutex> lock(mu_);
    return active_name_;
}

ArmPose ArmGestureController::clamp_pose(const ArmPose& pose) const {
    return {
        std::clamp(pose.left_shoulder, cfg_.left_shoulder_limits.min_deg, cfg_.left_shoulder_limits.max_deg),
        std::clamp(pose.left_elbow, cfg_.left_elbow_limits.min_deg, cfg_.left_elbow_limits.max_deg),
        std::clamp(pose.right_shoulder, cfg_.right_shoulder_limits.min_deg, cfg_.right_shoulder_limits.max_deg),
        std::clamp(pose.right_elbow, cfg_.right_elbow_limits.min_deg, cfg_.right_elbow_limits.max_deg),
    };
}

void ArmGestureController::apply_pose(const ArmPose& pose) {
    const ArmPose safe = clamp_pose(pose);
    current_ = safe;
    pca_.set_servo_angle(cfg_.left_shoulder_channel, safe.left_shoulder);
    pca_.set_servo_angle(cfg_.left_elbow_channel, safe.left_elbow);
    pca_.set_servo_angle(cfg_.right_shoulder_channel, safe.right_shoulder);
    pca_.set_servo_angle(cfg_.right_elbow_channel, safe.right_elbow);
}

void ArmGestureController::move_smooth(const ArmPose& target, int duration_ms) {
    ArmPose start_pose;
    {
        std::lock_guard<std::mutex> lock(mu_);
        start_pose = current_;
    }
    const int steps = std::max(1, duration_ms / 20);
    for (int i = 1; i <= steps; ++i) {
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!running_ || has_pending_) return;
        }
        const double t = static_cast<double>(i) / static_cast<double>(steps);
        const double ease = 0.5 - 0.5 * std::cos(M_PI * t);
        ArmPose interp{
            start_pose.left_shoulder + (target.left_shoulder - start_pose.left_shoulder) * ease,
            start_pose.left_elbow + (target.left_elbow - start_pose.left_elbow) * ease,
            start_pose.right_shoulder + (target.right_shoulder - start_pose.right_shoulder) * ease,
            start_pose.right_elbow + (target.right_elbow - start_pose.right_elbow) * ease,
        };
        {
            std::lock_guard<std::mutex> lock(mu_);
            apply_pose(interp);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void ArmGestureController::worker_loop() {
    const ArmPose neutral{cfg_.neutral_left_shoulder, cfg_.neutral_left_elbow,
                          cfg_.neutral_right_shoulder, cfg_.neutral_right_elbow};
    int speak_phase = 0;

    while (true) {
        ArmGesture job = ArmGesture::Neutral;
        bool run_job = false;
        bool do_speak = false;

        {
            std::unique_lock<std::mutex> lock(mu_);
            cv_.wait_for(lock, std::chrono::milliseconds(120), [&] {
                return !running_ || has_pending_ || speaking_.load();
            });
            if (!running_) break;

            if (has_pending_) {
                job = pending_gesture_;
                has_pending_ = false;
                run_job = true;
            } else if (speaking_.load()) {
                do_speak = true;
            }
        }

        if (run_job) {
            if (job == ArmGesture::Hello) {
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    active_name_ = "hello";
                }
                // Raise right arm forward + slight elbow bend (mirrors video 00:52)
                ArmPose hello_a{neutral.left_shoulder, neutral.left_elbow, 105.0, 115.0};
                ArmPose hello_b{neutral.left_shoulder, neutral.left_elbow, 92.0, 95.0};
                move_smooth(hello_a, 420);
                move_smooth(hello_b, 260);
                move_smooth(hello_a, 260);
                move_smooth(hello_b, 260);
                move_smooth(neutral, 480);
            } else if (job == ArmGesture::Namaste) {
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    active_name_ = "namaste";
                }
                // Raise arm(s) & bend elbow inward toward face/chest (mirrors video 00:43)
                ArmPose namaste{85.0, 95.0, 95.0, 85.0};
                move_smooth(namaste, 520);
                std::this_thread::sleep_for(std::chrono::milliseconds(850));
                move_smooth(neutral, 520);
            } else if (job == ArmGesture::Wow) {
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    active_name_ = "wow";
                }
                ArmPose wow{75.0, 65.0, 105.0, 115.0};
                move_smooth(wow, 380);
                std::this_thread::sleep_for(std::chrono::milliseconds(650));
                move_smooth(neutral, 480);
            } else {
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    active_name_ = "neutral";
                }
                move_smooth(neutral, 400);
            }
            {
                std::lock_guard<std::mutex> lock(mu_);
                active_name_ = speaking_.load() ? "speaking" : "neutral";
            }
        } else if (do_speak) {
            // Subtle human-like arm micro-gestures while talking
            {
                std::lock_guard<std::mutex> lock(mu_);
                active_name_ = "speaking";
            }
            speak_phase = (speak_phase + 1) % 2;
            const double ls = neutral.left_shoulder + (speak_phase ? 14.0 : 6.0);
            const double le = neutral.left_elbow + (speak_phase ? 20.0 : 8.0);
            const double rs = neutral.right_shoulder - (speak_phase ? 10.0 : 18.0);
            const double re = neutral.right_elbow - (speak_phase ? 12.0 : 22.0);
            move_smooth({ls, le, rs, re}, 420);

            if (!speaking_.load()) {
                move_smooth(neutral, 420);
                std::lock_guard<std::mutex> lock(mu_);
                active_name_ = "neutral";
            }
        }
    }
}

}  // namespace ninja_robot
