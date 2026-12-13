#include "ninja_robot/hardware/AutonomousController.hpp"

#include <iostream>

namespace ninja_robot {

AutonomousController::AutonomousController(const RobotConfig& cfg,
                                           MotorDriverL298N& base,
                                           NeckController& neck,
                                           const UltrasonicHCSR04& ultrasonic)
    : cfg_(cfg),
      base_(base),
      neck_(neck),
      ultrasonic_(ultrasonic),
      autonomous_(cfg.autonomous_default),
      patrol_(cfg.patrol_default),
      state_until_(std::chrono::steady_clock::now()),
      last_person_seen_(std::chrono::steady_clock::now() - std::chrono::seconds(10)) {
    phase_ = autonomous_.load() ? (patrol_.load() ? "cruising" : "standby") : "manual";
}

AutonomousController::~AutonomousController() {
    stop();
}

void AutonomousController::start() {
    if (running_.load()) return;
    running_.store(true);
    neck_.set_auto_track(autonomous_.load());
    worker_ = std::thread(&AutonomousController::loop, this);
    std::cout << "[Autonomy] Controller ready (mode=" << (autonomous_.load() ? "AUTONOMOUS" : "MANUAL")
              << ", patrol=" << (patrol_.load() ? "ON" : "OFF") << ")\n";
}

void AutonomousController::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
}

void AutonomousController::set_autonomous(bool enabled) {
    autonomous_.store(enabled);
    if (!enabled) {
        patrol_.store(false);
    }
    neck_.set_auto_track(enabled);

    bool stop_wheels = false;
    {
        std::lock_guard<std::mutex> lk(mu_);
        patrol_state_ = PatrolState::Cruise;
        if (!enabled) {
            stop_wheels = patrol_drove_wheels_;
            patrol_drove_wheels_ = false;
            phase_ = "manual";
        } else {
            phase_ = patrol_.load() ? "cruising" : "standby";
        }
    }
    if (stop_wheels) {
        base_.emergency_stop();
    }
    std::cout << "[Autonomy] Mode -> " << (enabled ? "AUTONOMOUS" : "MANUAL") << "\n";
}

void AutonomousController::set_patrol(bool enabled) {
    if (enabled) {
        autonomous_.store(true);
        neck_.set_auto_track(true);
    }
    patrol_.store(enabled);

    bool stop_wheels = false;
    {
        std::lock_guard<std::mutex> lk(mu_);
        patrol_state_ = PatrolState::Cruise;
        if (!enabled) {
            stop_wheels = patrol_drove_wheels_;
            patrol_drove_wheels_ = false;
            phase_ = autonomous_.load() ? "standby" : "manual";
        } else {
            phase_ = "cruising";
        }
    }
    if (stop_wheels) {
        base_.emergency_stop();
    }
    std::cout << "[Autonomy] Patrol -> " << (enabled ? "ON" : "OFF") << "\n";
}

void AutonomousController::notify_manual_override(bool disable_autonomous) {
    if (patrol_.exchange(false)) {
        std::lock_guard<std::mutex> lk(mu_);
        patrol_drove_wheels_ = false;
        patrol_state_ = PatrolState::Cruise;
        phase_ = disable_autonomous ? "manual" : "standby";
    }
    if (disable_autonomous) {
        set_autonomous(false);
    }
}

void AutonomousController::update_context(bool face_visible, RobotState ai_state) {
    face_visible_.store(face_visible);
    ai_state_.store(static_cast<int>(ai_state));
    if (face_visible) {
        std::lock_guard<std::mutex> lk(mu_);
        last_person_seen_ = std::chrono::steady_clock::now();
    }
}

std::string AutonomousController::phase() const {
    std::lock_guard<std::mutex> lk(mu_);
    return phase_;
}

void AutonomousController::loop() {
    while (running_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(60));

        if (!autonomous_.load()) {
            std::lock_guard<std::mutex> lk(mu_);
            phase_ = "manual";
            continue;
        }

        const bool person = face_visible_.load();
        const auto ai = static_cast<RobotState>(ai_state_.load());

        if (!patrol_.load()) {
            bool stop_wheels = false;
            {
                std::lock_guard<std::mutex> lk(mu_);
                stop_wheels = patrol_drove_wheels_;
                patrol_drove_wheels_ = false;
                phase_ = (person || ai != RobotState::Idle) ? "interacting" : "standby";
            }
            if (stop_wheels) {
                base_.emergency_stop();
            }
            continue;
        }

        const auto now = std::chrono::steady_clock::now();
        const bool busy_with_human = person || (ai != RobotState::Idle);

        std::unique_lock<std::mutex> lk(mu_);
        const bool recently_saw_human =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_person_seen_).count() < 1200;

        if (busy_with_human || recently_saw_human) {
            patrol_state_ = PatrolState::YieldPerson;
            phase_ = "talking";
            const bool need_stop = patrol_drove_wheels_;
            patrol_drove_wheels_ = false;
            lk.unlock();
            if (need_stop) {
                base_.set_wheel_speeds(0.0, 0.0);
            }
            continue;
        }

        if (patrol_state_ == PatrolState::YieldPerson) {
            patrol_state_ = PatrolState::Cruise;
        }

        const double dist_cm = ultrasonic_.distance_cm();
        const bool blocked = ultrasonic_.obstacle_detected() || (dist_cm < cfg_.patrol_avoid_cm);

        if (patrol_state_ == PatrolState::Cruise) {
            if (blocked) {
                patrol_state_ = PatrolState::AvoidBrake;
                state_until_ = now + std::chrono::milliseconds(200);
                phase_ = "avoiding";
                patrol_drove_wheels_ = true;
                lk.unlock();
                base_.set_wheel_speeds(0.0, 0.0);
            } else {
                phase_ = "cruising";
                patrol_drove_wheels_ = true;
                const double spd = cfg_.patrol_speed;
                lk.unlock();
                base_.set_wheel_speeds(spd, spd);
            }
        } else if (patrol_state_ == PatrolState::AvoidBrake) {
            phase_ = "avoiding";
            if (now >= state_until_) {
                patrol_state_ = PatrolState::AvoidTurn;
                state_until_ = now + std::chrono::milliseconds(cfg_.patrol_turn_ms);
                const double turn_spd = std::min(0.85, cfg_.patrol_speed + 0.15);
                const bool tr = turn_right_next_;
                turn_right_next_ = !turn_right_next_;
                patrol_drove_wheels_ = true;
                lk.unlock();
                base_.set_wheel_speeds(tr ? turn_spd : -turn_spd, tr ? -turn_spd : turn_spd);
            } else {
                lk.unlock();
                base_.set_wheel_speeds(0.0, 0.0);
            }
        } else if (patrol_state_ == PatrolState::AvoidTurn) {
            phase_ = "avoiding";
            if (now >= state_until_) {
                patrol_state_ = PatrolState::PostTurnSettle;
                state_until_ = now + std::chrono::milliseconds(160);
                patrol_drove_wheels_ = true;
                lk.unlock();
                base_.set_wheel_speeds(0.0, 0.0);
            } else {
                lk.unlock();
            }
        } else {
            phase_ = "avoiding";
            if (now >= state_until_) {
                patrol_state_ = PatrolState::Cruise;
            }
            lk.unlock();
            base_.set_wheel_speeds(0.0, 0.0);
        }
    }
}

}  // namespace ninja_robot
