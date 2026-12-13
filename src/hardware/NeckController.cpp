#include "ninja_robot/hardware/NeckController.hpp"

#include <algorithm>
#include <cmath>

namespace ninja_robot {

NeckController::NeckController(PCA9685& pca, const RobotConfig& cfg)
    : pca_(pca),
      cfg_(cfg),
      pan_deg_(cfg.pan_center_deg),
      tilt_deg_(cfg.tilt_center_deg),
      last_seen_(std::chrono::steady_clock::now()) {}

NeckController::~NeckController() {
    stop();
}

void NeckController::start() {
    if (running_.load()) return;
    running_.store(true);
    worker_ = std::thread(&NeckController::control_loop, this);
}

void NeckController::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
}

void NeckController::center() {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = cfg_.pan_center_deg;
    tilt_deg_ = cfg_.tilt_center_deg;
    target_err_x_ = 0.0;
    target_err_y_ = 0.0;
    prev_err_x_ = 0.0;
    prev_err_y_ = 0.0;
    vel_pan_ = 0.0;
    vel_tilt_ = 0.0;
    apply_locked();
}

void NeckController::set_auto_track(bool enabled) {
    auto_track_.store(enabled);
}

void NeckController::update_tracking(double norm_err_x, double norm_err_y, bool target_visible) {
    std::lock_guard<std::mutex> lock(mu_);
    target_visible_ = target_visible;
    if (target_visible) {
        target_err_x_ = std::clamp(norm_err_x, -1.0, 1.0);
        target_err_y_ = std::clamp(norm_err_y, -1.0, 1.0);
        last_seen_ = std::chrono::steady_clock::now();
    }
}

void NeckController::control_loop() {
    // Dedicated 50 Hz servo control & smoothing loop (matches PCA9685 50 Hz frame rate)
    constexpr double kDt = 0.020;
    while (running_.load()) {
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (auto_track_.load()) {
                const auto now = std::chrono::steady_clock::now();
                if (!target_visible_) {
                    const double away_sec = std::chrono::duration<double>(now - last_seen_).count();
                    if (away_sec > cfg_.idle_recenter_sec) {
                        const double step_limit = 45.0 * kDt;
                        const double dp = std::clamp(cfg_.pan_center_deg - pan_deg_, -step_limit, step_limit);
                        const double dy = std::clamp(cfg_.tilt_center_deg - tilt_deg_, -step_limit, step_limit);
                        if (std::abs(dp) > 0.04 || std::abs(dy) > 0.04) {
                            pan_deg_ += dp;
                            tilt_deg_ += dy;
                            apply_locked();
                        }
                    }
                    vel_pan_ *= 0.7;
                    vel_tilt_ *= 0.7;
                    prev_err_x_ = 0.0;
                    prev_err_y_ = 0.0;
                } else {
                    const double ex = (std::abs(target_err_x_) < cfg_.neck_deadband) ? 0.0 : target_err_x_;
                    const double ey = (std::abs(target_err_y_) < cfg_.neck_deadband) ? 0.0 : target_err_y_;

                    // Decay error slightly if CV frame hasn't updated for >150ms
                    const double stale_sec = std::chrono::duration<double>(now - last_seen_).count();
                    const double decay = (stale_sec > 0.15) ? std::max(0.0, 1.0 - (stale_sec - 0.15) * 3.0) : 1.0;

                    const double dex = (ex - prev_err_x_) / kDt;
                    const double dey = (ey - prev_err_y_) / kDt;
                    prev_err_x_ = ex;
                    prev_err_y_ = ey;

                    double desired_vel_pan = (cfg_.kp_pan * ex + cfg_.kd_pan * dex) * decay;
                    double desired_vel_tilt = (cfg_.kp_tilt * ey + cfg_.kd_tilt * dey) * decay;

                    if (cfg_.pan_invert) desired_vel_pan = -desired_vel_pan;
                    if (cfg_.tilt_invert) desired_vel_tilt = -desired_vel_tilt;

                    // Exponential velocity smoothing eliminates stepper-like jitter while keeping speed fast
                    vel_pan_ = 0.45 * vel_pan_ + 0.55 * desired_vel_pan;
                    vel_tilt_ = 0.45 * vel_tilt_ + 0.55 * desired_vel_tilt;

                    vel_pan_ = std::clamp(vel_pan_, -cfg_.max_slew_deg_per_sec, cfg_.max_slew_deg_per_sec);
                    vel_tilt_ = std::clamp(vel_tilt_, -cfg_.max_slew_deg_per_sec, cfg_.max_slew_deg_per_sec);

                    const double d_pan = vel_pan_ * kDt;
                    const double d_tilt = vel_tilt_ * kDt;

                    if (std::abs(d_pan) > 0.03 || std::abs(d_tilt) > 0.03) {
                        pan_deg_ = std::clamp(pan_deg_ + d_pan, cfg_.pan_min_deg, cfg_.pan_max_deg);
                        tilt_deg_ = std::clamp(tilt_deg_ + d_tilt, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
                        apply_locked();
                    }
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void NeckController::set_angles(double pan_deg, double tilt_deg) {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = std::clamp(pan_deg, cfg_.pan_min_deg, cfg_.pan_max_deg);
    tilt_deg_ = std::clamp(tilt_deg, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
    vel_pan_ = 0.0;
    vel_tilt_ = 0.0;
    apply_locked();
}

void NeckController::nudge(double delta_pan_deg, double delta_tilt_deg) {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = std::clamp(pan_deg_ + delta_pan_deg, cfg_.pan_min_deg, cfg_.pan_max_deg);
    tilt_deg_ = std::clamp(tilt_deg_ + delta_tilt_deg, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
    apply_locked();
}

void NeckController::nod_once() {
    double base_pan, base_tilt;
    {
        std::lock_guard<std::mutex> lock(mu_);
        base_pan = pan_deg_;
        base_tilt = tilt_deg_;
    }
    set_angles(base_pan, std::clamp(base_tilt - 8.0, cfg_.tilt_min_deg, cfg_.tilt_max_deg));
    std::this_thread::sleep_for(std::chrono::milliseconds(160));
    set_angles(base_pan, std::clamp(base_tilt + 6.0, cfg_.tilt_min_deg, cfg_.tilt_max_deg));
    std::this_thread::sleep_for(std::chrono::milliseconds(160));
    set_angles(base_pan, base_tilt);
}

double NeckController::pan_deg() const {
    std::lock_guard<std::mutex> lock(mu_);
    return pan_deg_;
}

double NeckController::tilt_deg() const {
    std::lock_guard<std::mutex> lock(mu_);
    return tilt_deg_;
}

void NeckController::apply_locked() {
    pca_.set_servo_angle(cfg_.pan_channel, pan_deg_);
    pca_.set_servo_angle(cfg_.tilt_channel, tilt_deg_);
}

}  // namespace ninja_robot
