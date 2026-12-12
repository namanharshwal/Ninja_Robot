#pragma once

#include <atomic>
#include <functional>
#include <string>
#include <thread>

#include "ninja_robot/config/Config.hpp"

struct gpiod_chip;
struct gpiod_line_request;

namespace ninja_robot {

class UltrasonicHCSR04 {
public:
    explicit UltrasonicHCSR04(const RobotConfig& cfg);
    ~UltrasonicHCSR04();

    UltrasonicHCSR04(const UltrasonicHCSR04&) = delete;
    UltrasonicHCSR04& operator=(const UltrasonicHCSR04&) = delete;

    bool start();
    void stop();

    double distance_cm() const { return distance_cm_.load(); }
    bool obstacle_detected() const { return obstacle_detected_.load(); }
    bool is_hardware_active() const { return hardware_ready_.load(); }

    void set_obstacle_callback(std::function<void(double)> cb) { on_obstacle_ = std::move(cb); }

private:
    void poll_loop();
    double measure_once_cm();

    const RobotConfig& cfg_;
    gpiod_chip* chip_ = nullptr;
    gpiod_line_request* trig_req_ = nullptr;
    gpiod_line_request* echo_req_ = nullptr;

    std::atomic<bool> running_{false};
    std::atomic<bool> hardware_ready_{false};
    std::atomic<double> distance_cm_{200.0};
    std::atomic<bool> obstacle_detected_{false};
    std::thread worker_;
    std::function<void(double)> on_obstacle_;
};

}  // namespace ninja_robot
