#include "ninja_robot/hardware/MotorDriverL298N.hpp"

#include <algorithm>
#include <cmath>
#include <gpiod.h>
#include <iostream>

namespace ninja_robot {

MotorDriverL298N::MotorDriverL298N(const RobotConfig& cfg, const UltrasonicHCSR04& ultrasonic)
    : cfg_(cfg),
      ultrasonic_(ultrasonic),
      last_cmd_time_(std::chrono::steady_clock::now()),
      timed_end_time_(std::chrono::steady_clock::now()) {}

MotorDriverL298N::~MotorDriverL298N() {
    stop();
}

bool MotorDriverL298N::start() {
    if (running_.load()) return true;

    const bool is_zk = (cfg_.motor_driver_type != "l298n");
    chip_ = gpiod_chip_open(cfg_.gpio_chip.c_str());
    if (!chip_) {
        std::cerr << "[" << (is_zk ? "ZK-5AD" : "L298N") << "] Cannot open " << cfg_.gpio_chip
                  << "; running in SIMULATION mode\n";
        hardware_ready_.store(false);
    } else {
        auto* settings = gpiod_line_settings_new();
        gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
        gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);

        auto* lcfg = gpiod_line_config_new();
        if (is_zk) {
            unsigned int offsets[4] = {
                cfg_.zk5ad_d0_pin, cfg_.zk5ad_d1_pin,
                cfg_.zk5ad_d2_pin, cfg_.zk5ad_d3_pin};
            gpiod_line_config_add_line_settings(lcfg, offsets, 4, settings);
        } else {
            unsigned int offsets[6] = {
                cfg_.l298n_ena_pin, cfg_.l298n_in1_pin, cfg_.l298n_in2_pin,
                cfg_.l298n_enb_pin, cfg_.l298n_in3_pin, cfg_.l298n_in4_pin};
            gpiod_line_config_add_line_settings(lcfg, offsets, 6, settings);
        }

        auto* rcfg = gpiod_request_config_new();
        gpiod_request_config_set_consumer(rcfg, is_zk ? "ninja_zk5ad" : "ninja_l298n");
        motor_req_ = gpiod_chip_request_lines(chip_, rcfg, lcfg);

        gpiod_request_config_free(rcfg);
        gpiod_line_config_free(lcfg);
        gpiod_line_settings_free(settings);

        if (motor_req_) {
            hardware_ready_.store(true);
            if (is_zk) {
                std::cout << "[ZK-5AD] 4-pin PWM GPIO lines initialized (Left D0=GPIO" << cfg_.zk5ad_d0_pin
                          << ", D1=GPIO" << cfg_.zk5ad_d1_pin
                          << " | Right D2=GPIO" << cfg_.zk5ad_d2_pin
                          << ", D3=GPIO" << cfg_.zk5ad_d3_pin << " | 2x GA25-370 12V 60RPM)\n";
            } else {
                std::cout << "[L298N] GPIO lines initialized (ENA=" << cfg_.l298n_ena_pin
                          << ", ENB=" << cfg_.l298n_enb_pin << ")\n";
            }
        } else {
            std::cerr << "[" << (is_zk ? "ZK-5AD" : "L298N")
                      << "] GPIO request failed; running in SIMULATION mode\n";
            gpiod_chip_close(chip_);
            chip_ = nullptr;
            hardware_ready_.store(false);
        }
    }

    running_.store(true);
    worker_ = std::thread(&MotorDriverL298N::pwm_and_safety_loop, this);
    return hardware_ready_.load();
}

void MotorDriverL298N::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
    emergency_stop();
    if (motor_req_) {
        gpiod_line_request_release(motor_req_);
        motor_req_ = nullptr;
    }
    if (chip_) {
        gpiod_chip_close(chip_);
        chip_ = nullptr;
    }
    hardware_ready_.store(false);
}

void MotorDriverL298N::drive_360(double vx, double omega) {
    vx = std::clamp(vx, -1.0, 1.0);
    omega = std::clamp(omega, -1.0, 1.0);

    // Arcade / differential mixing: vx = forward, omega = +right / -left
    double left = vx + omega;
    double right = vx - omega;
    const double peak = std::max(1.0, std::max(std::abs(left), std::abs(right)));
    left /= peak;
    right /= peak;

    {
        std::lock_guard<std::mutex> lock(mu_);
        timed_move_active_ = false;
        motion_label_ = (std::abs(left) < 0.05 && std::abs(right) < 0.05) ? "stopped" : "manual_360";
    }
    set_wheel_speeds(left, right);
}

void MotorDriverL298N::set_wheel_speeds(double left_s, double right_s) {
    left_s = std::clamp(left_s, -1.0, 1.0);
    right_s = std::clamp(right_s, -1.0, 1.0);

    // Ultrasonic safety block on forward drive
    if (ultrasonic_.obstacle_detected() && (left_s > 0.05 && right_s > 0.05)) {
        left_s = 0.0;
        right_s = 0.0;
        std::lock_guard<std::mutex> lock(mu_);
        timed_move_active_ = false;
        motion_label_ = "blocked_obstacle";
    }

    left_speed_.store(left_s);
    right_speed_.store(right_s);
    {
        std::lock_guard<std::mutex> lock(mu_);
        last_cmd_time_ = std::chrono::steady_clock::now();
    }
    apply_direction_pins(left_s, right_s);
}

void MotorDriverL298N::emergency_stop() {
    left_speed_.store(0.0);
    right_speed_.store(0.0);
    {
        std::lock_guard<std::mutex> lock(mu_);
        timed_move_active_ = false;
        motion_label_ = "stopped";
    }
    apply_direction_pins(0.0, 0.0);
}

void MotorDriverL298N::schedule_timed_move(double left_s, double right_s, int duration_ms, const std::string& label) {
    if (ultrasonic_.obstacle_detected() && left_s > 0.0 && right_s > 0.0) {
        std::lock_guard<std::mutex> lock(mu_);
        motion_label_ = "blocked_obstacle";
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mu_);
        timed_move_active_ = true;
        timed_end_time_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(duration_ms);
        last_cmd_time_ = std::chrono::steady_clock::now();
        motion_label_ = label;
    }
    left_speed_.store(left_s);
    right_speed_.store(right_s);
    apply_direction_pins(left_s, right_s);
}

void MotorDriverL298N::command_move_forward() {
    schedule_timed_move(cfg_.base_default_speed, cfg_.base_default_speed, cfg_.forward_2ft_ms, "voice_forward");
}

void MotorDriverL298N::command_move_backward() {
    schedule_timed_move(-cfg_.base_default_speed, -cfg_.base_default_speed, cfg_.forward_2ft_ms, "voice_backward");
}

void MotorDriverL298N::command_turn_left_90() {
    schedule_timed_move(-cfg_.base_default_speed, cfg_.base_default_speed, cfg_.turn_90deg_ms, "voice_left_90");
}

void MotorDriverL298N::command_turn_right_90() {
    schedule_timed_move(cfg_.base_default_speed, -cfg_.base_default_speed, cfg_.turn_90deg_ms, "voice_right_90");
}

std::string MotorDriverL298N::motion_state() const {
    std::lock_guard<std::mutex> lock(mu_);
    return motion_label_;
}

void MotorDriverL298N::apply_direction_pins(double left_s, double right_s) {
    if (!hardware_ready_.load() || !motor_req_) return;

    auto val = [](bool high) { return high ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE; };
    const bool l_fwd = left_s > 0.05;
    const bool l_rev = left_s < -0.05;
    const bool r_fwd = right_s > 0.05;
    const bool r_rev = right_s < -0.05;

    if (cfg_.motor_driver_type != "l298n") {
        // ZK-5AD: ensure inactive or opposing half-bridge pins are immediately LOW
        if (!l_fwd) gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d0_pin, GPIOD_LINE_VALUE_INACTIVE);
        if (!l_rev) gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d1_pin, GPIOD_LINE_VALUE_INACTIVE);
        if (!r_fwd) gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d2_pin, GPIOD_LINE_VALUE_INACTIVE);
        if (!r_rev) gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d3_pin, GPIOD_LINE_VALUE_INACTIVE);
        return;
    }

    gpiod_line_request_set_value(motor_req_, cfg_.l298n_in1_pin, val(l_fwd));
    gpiod_line_request_set_value(motor_req_, cfg_.l298n_in2_pin, val(l_rev));
    gpiod_line_request_set_value(motor_req_, cfg_.l298n_in3_pin, val(r_fwd));
    gpiod_line_request_set_value(motor_req_, cfg_.l298n_in4_pin, val(r_rev));
    if (!l_fwd && !l_rev) gpiod_line_request_set_value(motor_req_, cfg_.l298n_ena_pin, GPIOD_LINE_VALUE_INACTIVE);
    if (!r_fwd && !r_rev) gpiod_line_request_set_value(motor_req_, cfg_.l298n_enb_pin, GPIOD_LINE_VALUE_INACTIVE);
}

void MotorDriverL298N::pwm_and_safety_loop() {
    // 100 Hz software PWM (10ms period split into 20 x 500us slices)
    int slice = 0;
    while (running_.load()) {
        const auto now = std::chrono::steady_clock::now();
        double ls = left_speed_.load();
        double rs = right_speed_.load();

        // Check obstacle guard continuously for forward drive
        if (ultrasonic_.obstacle_detected() && (ls > 0.05 && rs > 0.05)) {
            emergency_stop();
            {
                std::lock_guard<std::mutex> lock(mu_);
                motion_label_ = "blocked_obstacle";
            }
            ls = 0.0;
            rs = 0.0;
        }

        {
            std::lock_guard<std::mutex> lock(mu_);
            if (timed_move_active_) {
                if (now >= timed_end_time_) {
                    timed_move_active_ = false;
                    motion_label_ = "stopped";
                    ls = 0.0;
                    rs = 0.0;
                    left_speed_.store(0.0);
                    right_speed_.store(0.0);
                    apply_direction_pins(0.0, 0.0);
                }
            } else if ((std::abs(ls) > 0.05 || std::abs(rs) > 0.05) &&
                       std::chrono::duration_cast<std::chrono::milliseconds>(now - last_cmd_time_).count() >
                           cfg_.deadman_timeout_ms) {
                motion_label_ = "stopped";
                ls = 0.0;
                rs = 0.0;
                left_speed_.store(0.0);
                right_speed_.store(0.0);
                apply_direction_pins(0.0, 0.0);
            }
        }

        if (hardware_ready_.load() && motor_req_) {
            const int l_thresh = static_cast<int>(std::round(std::abs(ls) * 20.0));
            const int r_thresh = static_cast<int>(std::round(std::abs(rs) * 20.0));
            const auto l_pwm = (slice < l_thresh) ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE;
            const auto r_pwm = (slice < r_thresh) ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE;

            if (cfg_.motor_driver_type != "l298n") {
                gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d0_pin, (ls > 0.05) ? l_pwm : GPIOD_LINE_VALUE_INACTIVE);
                gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d1_pin, (ls < -0.05) ? l_pwm : GPIOD_LINE_VALUE_INACTIVE);
                gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d2_pin, (rs > 0.05) ? r_pwm : GPIOD_LINE_VALUE_INACTIVE);
                gpiod_line_request_set_value(motor_req_, cfg_.zk5ad_d3_pin, (rs < -0.05) ? r_pwm : GPIOD_LINE_VALUE_INACTIVE);
            } else {
                gpiod_line_request_set_value(motor_req_, cfg_.l298n_ena_pin, l_pwm);
                gpiod_line_request_set_value(motor_req_, cfg_.l298n_enb_pin, r_pwm);
            }
        }

        slice = (slice + 1) % 20;
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
}

}  // namespace ninja_robot
