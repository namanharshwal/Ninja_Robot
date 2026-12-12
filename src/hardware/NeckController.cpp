#include "ninja_robot/hardware/NeckController.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

namespace ninja_robot {

NeckController::NeckController(PCA9685& pca, const RobotConfig& cfg)
    : pca_(pca),
      cfg_(cfg),
      pan_deg_(cfg.pan_center_deg),
      tilt_deg_(cfg.tilt_center_deg),
      last_update_(std::chrono::steady_clock::now()),
      last_seen_(std::chrono::steady_clock::now()) {}

void NeckController::center() {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = cfg_.pan_center_deg;
    tilt_deg_ = cfg_.tilt_center_deg;
    prev_err_x_ = 0.0;
    prev_err_y_ = 0.0;
    apply_locked();
}

void NeckController::set_auto_track(bool enabled) {
    auto_track_.store(enabled);
}

void NeckController::update_tracking(double norm_err_x, double norm_err_y, bool target_visible) {
    if (!auto_track_.load()) return;

    std::lock_guard<std::mutex> lock(mu_);
    const auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_update_).count();
    dt = std::clamp(dt, 0.005, 0.25);
    last_update_ = now;

    if (!target_visible) {
        const double away_sec = std::chrono::duration<double>(now - last_seen_).count();
        if (away_sec > cfg_.idle_recenter_sec) {
            // Smoothly glide back toward neutral center
            const double max_step = 25.0 * dt;
            double dp = std::clamp(cfg_.pan_center_deg - pan_deg_, -max_step, max_step);
            double dy = std::clamp(cfg_.tilt_center_deg - tilt_deg_, -max_step, max_step);
            if (std::abs(dp) > 0.05 || std::abs(dy) > 0.05) {
                pan_deg_ += dp;
                tilt_deg_ += dy;
                apply_locked();
            }
        }
        prev_err_x_ = 0.0;
        prev_err_y_ = 0.0;
        return;
    }

    last_seen_ = now;

    // Deadband prevents hunting when face is already near center
    const double ex = (std::abs(norm_err_x) < cfg_.neck_deadband) ? 0.0 : norm_err_x;
    const double ey = (std::abs(norm_err_y) < cfg_.neck_deadband) ? 0.0 : norm_err_y;

    const double dex = (ex - prev_err_x_) / dt;
    const double dey = (ey - prev_err_y_) / dt;
    prev_err_x_ = ex;
    prev_err_y_ = ey;

    double d_pan = (cfg_.kp_pan * ex + cfg_.kd_pan * dex) * dt;
    double d_tilt = (cfg_.kp_tilt * ey + cfg_.kd_tilt * dey) * dt;

    if (cfg_.pan_invert) d_pan = -d_pan;
    if (cfg_.tilt_invert) d_tilt = -d_tilt;

    const double max_step = cfg_.max_slew_deg_per_sec * dt;
    d_pan = std::clamp(d_pan, -max_step, max_step);
    d_tilt = std::clamp(d_tilt, -max_step, max_step);

    if (std::abs(d_pan) > 0.05 || std::abs(d_tilt) > 0.05) {
        pan_deg_ = std::clamp(pan_deg_ + d_pan, cfg_.pan_min_deg, cfg_.pan_max_deg);
        tilt_deg_ = std::clamp(tilt_deg_ + d_tilt, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
        apply_locked();
    }
}

void NeckController::set_angles(double pan_deg, double tilt_deg) {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = std::clamp(pan_deg, cfg_.pan_min_deg, cfg_.pan_max_deg);
    tilt_deg_ = std::clamp(tilt_deg, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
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
