#include "ninja_robot/ui/FaceWindow.hpp"

#include <algorithm>
#include <cmath>
#include <QPainter>
#include <QPainterPath>

namespace ninja_robot {

FaceWindow::FaceWindow(QWidget* parent) : QWidget(parent) {
    setWindowTitle("Ninja Robot — Face Display");
    setMinimumSize(400, 240);
    setStyleSheet("background-color: #060A12;");

    anim_timer_ = new QTimer(this);
    connect(anim_timer_, &QTimer::timeout, this, &FaceWindow::on_tick);
    anim_timer_->start(33);  // ~30 FPS smooth animations
}

void FaceWindow::set_robot_state(RobotState state, const std::string& active_user) {
    state_ = state;
    active_user_ = active_user;
}

void FaceWindow::set_gaze(double norm_x, double norm_y, bool visible) {
    if (visible) {
        target_gaze_x_ = std::clamp(norm_x, -1.0, 1.0);
        target_gaze_y_ = std::clamp(norm_y, -1.0, 1.0);
    } else {
        target_gaze_x_ = 0.0;
        target_gaze_y_ = 0.0;
    }
}

void FaceWindow::set_mouth_amplitude(double rms) {
    mouth_amp_ = std::clamp(rms, 0.0, 1.0);
}

void FaceWindow::set_obstacle_alert(bool blocked) {
    obstacle_alert_ = blocked;
}

void FaceWindow::on_tick() {
    gaze_x_ += (target_gaze_x_ - gaze_x_) * 0.22;
    gaze_y_ += (target_gaze_y_ - gaze_y_) * 0.22;
    smooth_amp_ += (mouth_amp_ - smooth_amp_) * 0.45;
    pulse_phase_ += 0.14;

    ++blink_counter_;
    if (blink_counter_ > 110) {
        blink_phase_ = 1.0;
        if (blink_counter_ > 116) {
            blink_counter_ = 0;
            blink_phase_ = 0.0;
        }
    } else {
        blink_phase_ = 0.0;
    }
    update();
}

void FaceWindow::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const double w = width();
    const double h = height();
    p.fillRect(rect(), QColor(6, 10, 18));

    // Accent color reflects robot state
    QColor accent(0, 212, 255);  // Idle cyan
    if (obstacle_alert_) {
        accent = QColor(255, 82, 82);
    } else if (state_ == RobotState::ActiveListening) {
        accent = QColor(56, 239, 125);  // Listening green
    } else if (state_ == RobotState::Thinking) {
        accent = QColor(255, 193, 7);   // Thinking amber
    } else if (state_ == RobotState::Speaking) {
        accent = QColor(72, 219, 251);  // Speaking bright cyan
    }

    // Soft outer visor glow
    QRadialGradient bg_glow(w * 0.5, h * 0.48, std::max(w, h) * 0.52);
    QColor gcol = accent;
    gcol.setAlpha(28);
    bg_glow.setColorAt(0.0, gcol);
    bg_glow.setColorAt(1.0, QColor(6, 10, 18, 0));
    p.fillRect(rect(), bg_glow);

    // Eye geometry
    const double eye_w = w * 0.22;
    const double eye_h_base = h * 0.34;
    const double eye_h = (blink_phase_ > 0.5) ? (h * 0.025) : eye_h_base;
    const double eye_y = h * 0.36;
    const double left_cx = w * 0.31;
    const double right_cx = w * 0.69;

    auto draw_eye = [&](double cx) {
        QRectF er(cx - eye_w * 0.5, eye_y - eye_h * 0.5, eye_w, eye_h);
        QColor halo = accent;
        halo.setAlpha(60);
        p.setPen(Qt::NoPen);
        p.setBrush(halo);
        p.drawRoundedRect(er.adjusted(-8, -8, 8, 8), eye_w * 0.36, eye_w * 0.36);

        p.setBrush(accent);
        p.drawRoundedRect(er, eye_w * 0.32, eye_w * 0.32);

        if (blink_phase_ < 0.5) {
            // Gaze pupil
            const double px = cx + gaze_x_ * (eye_w * 0.20);
            const double py = eye_y + gaze_y_ * (eye_h * 0.18);
            const double pr = eye_w * 0.19;
            p.setBrush(QColor(8, 18, 30));
            p.drawEllipse(QPointF(px, py), pr, pr);

            // Specular highlight
            p.setBrush(QColor(255, 255, 255, 220));
            p.drawEllipse(QPointF(px - pr * 0.35, py - pr * 0.35), pr * 0.28, pr * 0.28);

            // Happy/greeting lower eyelid arc when speaking with known user
            if (state_ == RobotState::Speaking && !active_user_.empty()) {
                p.setBrush(QColor(6, 10, 18));
                p.drawEllipse(QPointF(cx, eye_y + eye_h * 0.58), eye_w * 0.45, eye_h * 0.22);
            }
        }
    };

    draw_eye(left_cx);
    draw_eye(right_cx);

    // Animated mouth / equalizer bars
    const double mouth_y = h * 0.74;
    if (state_ == RobotState::Speaking) {
        const int bars = 9;
        const double total_w = w * 0.34;
        const double step = total_w / bars;
        const double start_x = (w - total_w) * 0.5 + step * 0.2;
        p.setPen(Qt::NoPen);
        p.setBrush(accent);
        for (int i = 0; i < bars; ++i) {
            const double center_weight = 1.0 - std::abs(i - (bars - 1) * 0.5) / (bars * 0.6);
            const double wave = 0.5 + 0.5 * std::sin(pulse_phase_ * 2.2 + i * 0.8);
            const double bh = std::max(h * 0.025, h * 0.14 * (0.25 + 0.75 * smooth_amp_) * center_weight * (0.55 + 0.45 * wave));
            QRectF br(start_x + i * step, mouth_y - bh * 0.5, step * 0.62, bh);
            p.drawRoundedRect(br, 4, 4);
        }
    } else if (state_ == RobotState::Thinking) {
        for (int i = 0; i < 3; ++i) {
            const double r = h * 0.022 * (1.0 + 0.35 * std::sin(pulse_phase_ + i * 1.3));
            p.setPen(Qt::NoPen);
            p.setBrush(accent);
            p.drawEllipse(QPointF(w * 0.44 + i * w * 0.06, mouth_y), r, r);
        }
    } else {
        // Gentle friendly smile arc
        QPainterPath smile;
        const double mw = w * 0.22;
        const double curve = (state_ == RobotState::ActiveListening) ? h * 0.075 : h * 0.045;
        smile.moveTo(w * 0.5 - mw * 0.5, mouth_y);
        smile.quadTo(w * 0.5, mouth_y + curve, w * 0.5 + mw * 0.5, mouth_y);
        p.setPen(QPen(accent, std::max(4.0, h * 0.018), Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(smile);
    }

    // Subtle status pill at bottom
    p.setPen(QColor(180, 200, 220, 175));
    QFont f = font();
    f.setPointSizeF(std::max(9.0, h * 0.032));
    p.setFont(f);
    QString status = QString::fromStdString(robot_state_to_string(state_));
    if (!active_user_.empty()) {
        status += "  |  " + QString::fromStdString(active_user_);
    }
    if (obstacle_alert_) {
        status = "OBSTACLE ALERT";
    }
    p.drawText(QRectF(0, h * 0.87, w, h * 0.11), Qt::AlignCenter, status);
}

}  // namespace ninja_robot
