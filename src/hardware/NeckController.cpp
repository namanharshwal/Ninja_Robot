#include "ninja_robot/hardware/NeckController.hpp"

#include <algorithm>
#include <cmath>

namespace ninja_robot {

NeckController::NeckController(PCA9685& pca, const RobotConfig& cfg)
    : pca_(pca),
      cfg_(cfg),
      pan_deg_(cfg.pan_center_deg),
      tilt_deg_(cfg.tilt_center_deg),
      last_seen_(std::chrono::steady_clock::now()),
      last_frame_time_(std::chrono::steady_clock::now()),
      pan_invert_(cfg.pan_invert),
      tilt_invert_(cfg.tilt_invert) {}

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
    cv_.notify_all();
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
    prev_frame_err_x_ = 0.0;
    prev_frame_err_y_ = 0.0;
    err_vx_ = 0.0;
    err_vy_ = 0.0;
    vel_pan_ = 0.0;
    vel_tilt_ = 0.0;
    apply_locked(true);
}

void NeckController::set_auto_track(bool enabled) {
    auto_track_.store(enabled);
}

void NeckController::set_invert(bool pan_inv, bool tilt_inv) {
    pan_invert_.store(pan_inv);
    tilt_invert_.store(tilt_inv);
}

void NeckController::set_tilt_invert(bool tilt_inv) {
    tilt_invert_.store(tilt_inv);
}

void NeckController::start_demo_sweep() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        scan_phase_ = 0.0;
        demo_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    }
    cv_.notify_one();
}

void NeckController::update_tracking(double norm_err_x, double norm_err_y, bool target_visible) {
    bool wake = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        const auto now = std::chrono::steady_clock::now();
        const bool was_vis = target_visible_;
        target_visible_ = target_visible;
        if (target_visible) {
            const double nx = std::clamp(norm_err_x, -1.0, 1.0);
            const double ny = std::clamp(norm_err_y, -1.0, 1.0);
            if (was_vis) {
                double frame_dt = std::chrono::duration<double>(now - last_frame_time_).count();
                frame_dt = std::clamp(frame_dt, 0.018, 0.25);
                const double raw_vx = std::clamp((nx - prev_frame_err_x_) / frame_dt, -4.0, 4.0);
                const double raw_vy = std::clamp((ny - prev_frame_err_y_) / frame_dt, -4.0, 4.0);
                err_vx_ = 0.50 * err_vx_ + 0.50 * raw_vx;
                err_vy_ = 0.50 * err_vy_ + 0.50 * raw_vy;
            } else {
                err_vx_ = 0.0;
                err_vy_ = 0.0;
            }
            target_err_x_ = nx;
            target_err_y_ = ny;
            prev_frame_err_x_ = nx;
            prev_frame_err_y_ = ny;
            last_seen_ = now;
            last_frame_time_ = now;
            new_measurement_ = true;
            wake = true;
        } else if (was_vis) {
            err_vx_ = 0.0;
            err_vy_ = 0.0;
        }
    }
    if (wake) cv_.notify_one();
}

void NeckController::control_loop() {
    auto last_step = std::chrono::steady_clock::now();
    auto shape_err = [&](double e) -> double {
        const double ae = std::abs(e);
        const double db = std::max(0.005, cfg_.neck_deadband);
        if (ae <= db) return 0.0;
        const double lin = (ae - db) / (1.0 - db);
        const double curved = 0.85 * lin + 0.15 * lin * lin;
        return (e > 0.0) ? curved : -curved;
    };

    while (running_.load()) {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait_for(lock, std::chrono::milliseconds(12),
                     [&] { return !running_.load() || new_measurement_; });
        if (!running_.load()) break;

        const auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_step).count();
        if (dt < 0.010) {
            // Rate-limit to ~85-100 Hz loop feeding 60 Hz PCA9685 smoothly
            new_measurement_ = false;
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(10 - static_cast<int>(dt * 1000.0)));
            continue;
        }
        last_step = now;
        dt = std::clamp(dt, 0.014, 0.045);
        new_measurement_ = false;

        const bool in_demo = (now < demo_until_);
        if (!auto_track_.load() && !in_demo) continue;

        if (in_demo || !target_visible_) {
            const double away_sec = std::chrono::duration<double>(now - last_seen_).count();
            if (in_demo || (cfg_.scan_when_idle && away_sec > cfg_.scan_after_sec)) {
                scan_phase_ += dt;
                const double pan_span = std::max(10.0, (cfg_.pan_max_deg - cfg_.pan_min_deg) * 0.42);
                const double tilt_span = std::max(10.0, (cfg_.tilt_max_deg - cfg_.tilt_min_deg) * 0.34);
                const double freq = in_demo ? 1.8 : 0.75;
                const double scan_pan = cfg_.pan_center_deg + pan_span * std::sin(freq * scan_phase_);
                const double scan_tilt = cfg_.tilt_center_deg + tilt_span * std::sin(freq * 1.6 * scan_phase_ + 0.5);
                const double pan_lim = in_demo ? 110.0 * dt : 42.0 * dt;
                const double tilt_lim = in_demo ? 95.0 * dt : 34.0 * dt;
                const double dp = std::clamp(scan_pan - pan_deg_, -pan_lim, pan_lim);
                const double dy = std::clamp(scan_tilt - tilt_deg_, -tilt_lim, tilt_lim);
                if (std::abs(dp) > 0.02 || std::abs(dy) > 0.02) {
                    pan_deg_ = std::clamp(pan_deg_ + dp, cfg_.pan_min_deg, cfg_.pan_max_deg);
                    tilt_deg_ = std::clamp(tilt_deg_ + dy, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
                    apply_locked(false);
                }
            } else if (!cfg_.scan_when_idle && away_sec > cfg_.idle_recenter_sec) {
                const double step_limit = 55.0 * dt;
                const double dp = std::clamp(cfg_.pan_center_deg - pan_deg_, -step_limit, step_limit);
                const double dy = std::clamp(cfg_.tilt_center_deg - tilt_deg_, -step_limit, step_limit);
                if (std::abs(dp) > 0.04 || std::abs(dy) > 0.04) {
                    pan_deg_ += dp;
                    tilt_deg_ += dy;
                    apply_locked(false);
                }
            }
            vel_pan_ *= 0.65;
            vel_tilt_ *= 0.65;
            err_vx_ = 0.0;
            err_vy_ = 0.0;
        } else {
            scan_phase_ = 0.0;
            const double ex = shape_err(target_err_x_);
            const double ey = shape_err(target_err_y_);

            const double stale_sec = std::chrono::duration<double>(now - last_seen_).count();
            const double decay = (stale_sec > 0.35) ? std::max(0.0, 1.0 - (stale_sec - 0.35) * 3.0) : 1.0;

            const double vx_term = (ex == 0.0) ? 0.0 : err_vx_;
            const double vy_term = (ey == 0.0) ? 0.0 : err_vy_;

            double desired_vel_pan = (cfg_.kp_pan * ex + cfg_.kd_pan * vx_term) * decay;
            double desired_vel_tilt = (cfg_.kp_tilt * ey + cfg_.kd_tilt * vy_term) * decay;

            if (pan_invert_.load()) desired_vel_pan = -desired_vel_pan;
            if (tilt_invert_.load()) desired_vel_tilt = -desired_vel_tilt;

            // Anti-stiction feedforward overcomes static gear & camera-weight friction instantaneously
            if (ex != 0.0 && std::abs(vel_pan_) < 8.0 && std::abs(desired_vel_pan) > 1.5) {
                desired_vel_pan += std::copysign(8.0, desired_vel_pan);
            }
            if (ey != 0.0 && std::abs(vel_tilt_) < 14.0 && std::abs(desired_vel_tilt) > 1.5) {
                desired_vel_tilt += std::copysign(18.0, desired_vel_tilt);
            }

            err_vx_ *= 0.82;
            err_vy_ *= 0.82;

            // Near-zero-lag velocity blend synchronized across both servos
            vel_pan_ = 0.12 * vel_pan_ + 0.88 * desired_vel_pan;
            vel_tilt_ = 0.12 * vel_tilt_ + 0.88 * desired_vel_tilt;

            vel_pan_ = std::clamp(vel_pan_, -cfg_.max_slew_deg_per_sec, cfg_.max_slew_deg_per_sec);
            vel_tilt_ = std::clamp(vel_tilt_, -cfg_.max_slew_deg_per_sec, cfg_.max_slew_deg_per_sec);

            const double d_pan = vel_pan_ * dt;
            const double d_tilt = vel_tilt_ * dt;

            if (std::abs(d_pan) > 0.015 || std::abs(d_tilt) > 0.015) {
                pan_deg_ = std::clamp(pan_deg_ + d_pan, cfg_.pan_min_deg, cfg_.pan_max_deg);
                tilt_deg_ = std::clamp(tilt_deg_ + d_tilt, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
                apply_locked(false);
            }
        }
    }
}

void NeckController::set_angles(double pan_deg, double tilt_deg) {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = std::clamp(pan_deg, cfg_.pan_min_deg, cfg_.pan_max_deg);
    tilt_deg_ = std::clamp(tilt_deg, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
    vel_pan_ = 0.0;
    vel_tilt_ = 0.0;
    apply_locked(true);
}

void NeckController::nudge(double delta_pan_deg, double delta_tilt_deg) {
    std::lock_guard<std::mutex> lock(mu_);
    pan_deg_ = std::clamp(pan_deg_ + delta_pan_deg, cfg_.pan_min_deg, cfg_.pan_max_deg);
    tilt_deg_ = std::clamp(tilt_deg_ + delta_tilt_deg, cfg_.tilt_min_deg, cfg_.tilt_max_deg);
    apply_locked(true);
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

void NeckController::apply_locked(bool force) {
    if (force || std::abs(pan_deg_ - last_hw_pan_) >= 0.08) {
        pca_.set_servo_angle(cfg_.pan_channel, pan_deg_);
        last_hw_pan_ = pan_deg_;
    }
    if (force || std::abs(tilt_deg_ - last_hw_tilt_) >= 0.08) {
        pca_.set_servo_angle(cfg_.tilt_channel, tilt_deg_);
        last_hw_tilt_ = tilt_deg_;
    }
}

}  // namespace ninja_robot
