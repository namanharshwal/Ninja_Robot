#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "ninja_robot/ai/ConversationManager.hpp"
#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/MotorDriverL298N.hpp"
#include "ninja_robot/hardware/NeckController.hpp"
#include "ninja_robot/hardware/UltrasonicHCSR04.hpp"

namespace ninja_robot {

class AutonomousController {
public:
    AutonomousController(const RobotConfig& cfg,
                         MotorDriverL298N& base,
                         NeckController& neck,
                         const UltrasonicHCSR04& ultrasonic);
    ~AutonomousController();

    AutonomousController(const AutonomousController&) = delete;
    AutonomousController& operator=(const AutonomousController&) = delete;

    void start();
    void stop();

    void set_autonomous(bool enabled);
    void set_patrol(bool enabled);
    void notify_manual_override(bool disable_autonomous = false);
    void update_context(bool face_visible, RobotState ai_state);

    bool is_autonomous() const { return autonomous_.load(); }
    bool is_patrol() const { return patrol_.load(); }
    std::string phase() const;

private:
    enum class PatrolState { Cruise, AvoidBrake, AvoidTurn, PostTurnSettle, YieldPerson };

    void loop();

    const RobotConfig& cfg_;
    MotorDriverL298N& base_;
    NeckController& neck_;
    const UltrasonicHCSR04& ultrasonic_;

    std::atomic<bool> running_{false};
    std::atomic<bool> autonomous_{true};
    std::atomic<bool> patrol_{false};
    std::atomic<bool> face_visible_{false};
    std::atomic<int> ai_state_{static_cast<int>(RobotState::Idle)};

    mutable std::mutex mu_;
    PatrolState patrol_state_{PatrolState::Cruise};
    std::chrono::steady_clock::time_point state_until_;
    std::chrono::steady_clock::time_point last_person_seen_;
    bool turn_right_next_ = true;
    bool patrol_drove_wheels_ = false;
    std::string phase_ = "standby";
    std::thread worker_;
};

}  // namespace ninja_robot
