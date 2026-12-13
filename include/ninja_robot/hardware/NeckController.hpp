#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/PCA9685.hpp"

namespace ninja_robot {

class NeckController {
public:
    NeckController(PCA9685& pca, const RobotConfig& cfg);
    ~NeckController();

    void start();
    void stop();

    void center();
    void set_auto_track(bool enabled);
    bool is_auto_track() const { return auto_track_.load(); }
    void set_invert(bool pan_inv, bool tilt_inv);
    void set_tilt_invert(bool tilt_inv);
    bool tilt_invert() const { return tilt_invert_.load(); }
    void start_demo_sweep();

    // err_x, err_y normalized to [-1.0, +1.0] relative to frame center
    void update_tracking(double norm_err_x, double norm_err_y, bool target_visible);

    // Direct manual target angles
    void set_angles(double pan_deg, double tilt_deg);
    void nudge(double delta_pan_deg, double delta_tilt_deg);

    // Subtle nod/shake expression
    void nod_once();

    double pan_deg() const;
    double tilt_deg() const;

private:
    void control_loop();
    void apply_locked(bool force = false);

    PCA9685& pca_;
    const RobotConfig& cfg_;
    mutable std::mutex mu_;
    std::condition_variable cv_;

    double pan_deg_;
    double tilt_deg_;
    double last_hw_pan_ = -999.0;
    double last_hw_tilt_ = -999.0;
    double target_err_x_ = 0.0;
    double target_err_y_ = 0.0;
    double prev_frame_err_x_ = 0.0;
    double prev_frame_err_y_ = 0.0;
    double err_vx_ = 0.0;
    double err_vy_ = 0.0;
    double vel_pan_ = 0.0;
    double vel_tilt_ = 0.0;
    double scan_phase_ = 0.0;
    bool target_visible_ = false;
    bool new_measurement_ = false;
    std::chrono::steady_clock::time_point last_seen_;
    std::chrono::steady_clock::time_point last_frame_time_;
    std::chrono::steady_clock::time_point demo_until_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> auto_track_{true};
    std::atomic<bool> pan_invert_{true};
    std::atomic<bool> tilt_invert_{false};
    std::thread worker_;
};

}  // namespace ninja_robot
