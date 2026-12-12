#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/UltrasonicHCSR04.hpp"

struct gpiod_chip;
struct gpiod_line_request;

namespace ninja_robot {

class MotorDriverL298N {
public:
    MotorDriverL298N(const RobotConfig& cfg, const UltrasonicHCSR04& ultrasonic);
    ~MotorDriverL298N();

    MotorDriverL298N(const MotorDriverL298N&) = delete;
    MotorDriverL298N& operator=(const MotorDriverL298N&) = delete;

    bool start();
    void stop();

    // 360-degree joystick control: vx in [-1..1] (forward/back), omega in [-1..1] (left/right)
    void drive_360(double vx, double omega);
    void set_wheel_speeds(double left_speed, double right_speed);
    void emergency_stop();

    // Calibrated voice commands (non-blocking)
    void command_move_forward();
    void command_move_backward();
    void command_turn_left_90();
    void command_turn_right_90();

    bool is_hardware_active() const { return hardware_ready_.load(); }
    double left_speed() const { return left_speed_.load(); }
    double right_speed() const { return right_speed_.load(); }
    std::string motion_state() const;

private:
    void pwm_and_safety_loop();
    void apply_direction_pins(double left_s, double right_s);
    void schedule_timed_move(double left_s, double right_s, int duration_ms, const std::string& label);

    const RobotConfig& cfg_;
    const UltrasonicHCSR04& ultrasonic_;

    gpiod_chip* chip_ = nullptr;
    gpiod_line_request* motor_req_ = nullptr;

    std::atomic<bool> running_{false};
    std::atomic<bool> hardware_ready_{false};
    std::atomic<double> left_speed_{0.0};
    std::atomic<double> right_speed_{0.0};

    mutable std::mutex mu_;
    std::chrono::steady_clock::time_point last_cmd_time_;
    std::chrono::steady_clock::time_point timed_end_time_;
    bool timed_move_active_ = false;
    std::string motion_label_ = "stopped";
    std::thread worker_;
};

}  // namespace ninja_robot
