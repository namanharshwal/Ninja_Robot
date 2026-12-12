#pragma once

#include <QTimer>
#include <QWidget>
#include <string>

#include "ninja_robot/ai/ConversationManager.hpp"

namespace ninja_robot {

class FaceWindow : public QWidget {
    Q_OBJECT
public:
    explicit FaceWindow(QWidget* parent = nullptr);

    void set_robot_state(RobotState state, const std::string& active_user);
    void set_gaze(double norm_x, double norm_y, bool visible);
    void set_mouth_amplitude(double rms);
    void set_obstacle_alert(bool blocked);

protected:
    void paintEvent(QPaintEvent* event) override;

private slots:
    void on_tick();

private:
    RobotState state_ = RobotState::Idle;
    std::string active_user_;
    double target_gaze_x_ = 0.0;
    double target_gaze_y_ = 0.0;
    double gaze_x_ = 0.0;
    double gaze_y_ = 0.0;
    double mouth_amp_ = 0.0;
    double smooth_amp_ = 0.0;
    bool obstacle_alert_ = false;

    double blink_phase_ = 0.0;
    int blink_counter_ = 0;
    double pulse_phase_ = 0.0;
    QTimer* anim_timer_ = nullptr;
};

}  // namespace ninja_robot
