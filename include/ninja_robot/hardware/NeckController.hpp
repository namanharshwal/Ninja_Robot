#pragma once

#include <atomic>
#include <chrono>
#include <mutex>

#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/PCA9685.hpp"

namespace ninja_robot {

class NeckController {
public:
    NeckController(PCA9685& pca, const RobotConfig& cfg);

    void center();
    void set_auto_track(bool enabled);
    bool is_auto_track() const { return auto_track_.load(); }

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
    void apply_locked();

    PCA9685& pca_;
    const RobotConfig& cfg_;
    mutable std::mutex mu_;

    double pan_deg_;
    double tilt_deg_;
    double prev_err_x_ = 0.0;
    double prev_err_y_ = 0.0;
    std::chrono::steady_clock::time_point last_update_;
    std::chrono::steady_clock::time_point last_seen_;
    std::atomic<bool> auto_track_{true};
};

}  // namespace ninja_robot
