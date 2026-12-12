#include "ninja_robot/hardware/UltrasonicHCSR04.hpp"

#include <chrono>
#include <gpiod.h>
#include <iostream>

namespace ninja_robot {

UltrasonicHCSR04::UltrasonicHCSR04(const RobotConfig& cfg) : cfg_(cfg) {}

UltrasonicHCSR04::~UltrasonicHCSR04() {
    stop();
}

bool UltrasonicHCSR04::start() {
    if (running_.load()) return true;

    chip_ = gpiod_chip_open(cfg_.gpio_chip.c_str());
    if (!chip_) {
        std::cerr << "[HC-SR04] Could not open " << cfg_.gpio_chip
                  << "; running in SIMULATION mode\n";
        hardware_ready_.store(false);
    } else {
        auto* trig_settings = gpiod_line_settings_new();
        gpiod_line_settings_set_direction(trig_settings, GPIOD_LINE_DIRECTION_OUTPUT);
        gpiod_line_settings_set_output_value(trig_settings, GPIOD_LINE_VALUE_INACTIVE);

        auto* trig_cfg = gpiod_line_config_new();
        unsigned int trig_off = cfg_.ultrasonic_trig_pin;
        gpiod_line_config_add_line_settings(trig_cfg, &trig_off, 1, trig_settings);

        auto* trig_rcfg = gpiod_request_config_new();
        gpiod_request_config_set_consumer(trig_rcfg, "ninja_hcsr04_trig");
        trig_req_ = gpiod_chip_request_lines(chip_, trig_rcfg, trig_cfg);

        gpiod_request_config_free(trig_rcfg);
        gpiod_line_config_free(trig_cfg);
        gpiod_line_settings_free(trig_settings);

        auto* echo_settings = gpiod_line_settings_new();
        gpiod_line_settings_set_direction(echo_settings, GPIOD_LINE_DIRECTION_INPUT);
        gpiod_line_settings_set_bias(echo_settings, GPIOD_LINE_BIAS_PULL_DOWN);

        auto* echo_cfg = gpiod_line_config_new();
        unsigned int echo_off = cfg_.ultrasonic_echo_pin;
        gpiod_line_config_add_line_settings(echo_cfg, &echo_off, 1, echo_settings);

        auto* echo_rcfg = gpiod_request_config_new();
        gpiod_request_config_set_consumer(echo_rcfg, "ninja_hcsr04_echo");
        echo_req_ = gpiod_chip_request_lines(chip_, echo_rcfg, echo_cfg);

        gpiod_request_config_free(echo_rcfg);
        gpiod_line_config_free(echo_cfg);
        gpiod_line_settings_free(echo_settings);

        if (trig_req_ && echo_req_) {
            hardware_ready_.store(true);
            std::cout << "[HC-SR04] Initialized TRIG GPIO" << cfg_.ultrasonic_trig_pin
                      << " ECHO GPIO" << cfg_.ultrasonic_echo_pin << "\n";
        } else {
            std::cerr << "[HC-SR04] GPIO line request failed; running in SIMULATION mode\n";
            if (trig_req_) gpiod_line_request_release(trig_req_);
            if (echo_req_) gpiod_line_request_release(echo_req_);
            trig_req_ = nullptr;
            echo_req_ = nullptr;
            gpiod_chip_close(chip_);
            chip_ = nullptr;
            hardware_ready_.store(false);
        }
    }

    running_.store(true);
    worker_ = std::thread(&UltrasonicHCSR04::poll_loop, this);
    return hardware_ready_.load();
}

void UltrasonicHCSR04::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
    if (trig_req_) {
        gpiod_line_request_release(trig_req_);
        trig_req_ = nullptr;
    }
    if (echo_req_) {
        gpiod_line_request_release(echo_req_);
        echo_req_ = nullptr;
    }
    if (chip_) {
        gpiod_chip_close(chip_);
        chip_ = nullptr;
    }
    hardware_ready_.store(false);
}

double UltrasonicHCSR04::measure_once_cm() {
    if (!hardware_ready_.load() || !trig_req_ || !echo_req_) {
        return 200.0;
    }

    // 10us trigger pulse
    gpiod_line_request_set_value(trig_req_, cfg_.ultrasonic_trig_pin, GPIOD_LINE_VALUE_INACTIVE);
    std::this_thread::sleep_for(std::chrono::microseconds(4));
    gpiod_line_request_set_value(trig_req_, cfg_.ultrasonic_trig_pin, GPIOD_LINE_VALUE_ACTIVE);
    std::this_thread::sleep_for(std::chrono::microseconds(12));
    gpiod_line_request_set_value(trig_req_, cfg_.ultrasonic_trig_pin, GPIOD_LINE_VALUE_INACTIVE);

    const auto wait_start = std::chrono::steady_clock::now();
    while (gpiod_line_request_get_value(echo_req_, cfg_.ultrasonic_echo_pin) == GPIOD_LINE_VALUE_INACTIVE) {
        if (std::chrono::steady_clock::now() - wait_start > std::chrono::milliseconds(15)) {
            return -1.0;  // Sensor not wired or timeout
        }
    }

    const auto echo_start = std::chrono::steady_clock::now();
    while (gpiod_line_request_get_value(echo_req_, cfg_.ultrasonic_echo_pin) == GPIOD_LINE_VALUE_ACTIVE) {
        if (std::chrono::steady_clock::now() - echo_start > std::chrono::milliseconds(25)) {
            return 400.0;
        }
    }
    const auto echo_end = std::chrono::steady_clock::now();
    const double us = std::chrono::duration<double, std::micro>(echo_end - echo_start).count();
    return (us * 0.0343) / 2.0;
}

void UltrasonicHCSR04::poll_loop() {
    double filtered = 200.0;
    int consecutive_timeouts = 0;

    while (running_.load()) {
        double raw = measure_once_cm();
        if (raw < 0.0) {
            ++consecutive_timeouts;
            if (consecutive_timeouts >= 10) {
                // Keep safe fallback distance if sensor disconnected physically
                distance_cm_.store(200.0);
                obstacle_detected_.store(false);
            }
        } else {
            consecutive_timeouts = 0;
            filtered = 0.65 * raw + 0.35 * filtered;
            distance_cm_.store(filtered);
            const bool blocked = filtered > 1.5 && filtered < cfg_.stop_distance_cm;
            const bool prev = obstacle_detected_.exchange(blocked);
            if (blocked && !prev && on_obstacle_) {
                on_obstacle_(filtered);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.ultrasonic_poll_ms));
    }
}

}  // namespace ninja_robot
