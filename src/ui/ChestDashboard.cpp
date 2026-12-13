#include "ninja_robot/ui/ChestDashboard.hpp"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QImage>
#include <QPixmap>
#include <QScrollBar>
#include <QVBoxLayout>

namespace ninja_robot {

ChestDashboard::ChestDashboard(const RobotConfig& cfg, QWidget* parent)
    : QWidget(parent), cfg_(cfg) {
    setWindowTitle("Ninja Robot — Control Console");
    setMinimumSize(640, 400);
    setStyleSheet(
        "QWidget { background-color: #0E131D; color: #EAF0F6; font-size: 11pt; }"
        "QTabWidget::pane { border: 1px solid #243044; border-radius: 6px; }"
        "QTabBar::tab { background: #182130; padding: 8px 14px; border-top-left-radius: 6px; border-top-right-radius: 6px; margin-right: 4px; }"
        "QTabBar::tab:selected { background: #00A8E8; color: #050B14; font-weight: bold; }"
        "QPushButton { background-color: #1D283A; border: 1px solid #2F415E; border-radius: 6px; padding: 8px 12px; }"
        "QPushButton:pressed { background-color: #00A8E8; color: #050B14; }"
        "QLineEdit, QTextEdit, QListWidget { background-color: #141B28; border: 1px solid #2A3950; border-radius: 6px; padding: 5px; }");
    build_ui();
}

void ChestDashboard::emit_cmd(const std::string& type, double a, double b, const std::string& text) {
    if (!on_cmd_) return;
    RemoteCommand cmd;
    cmd.type = type;
    cmd.a = a;
    cmd.b = b;
    cmd.text = text;
    on_cmd_(cmd);
}

void ChestDashboard::build_ui() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(10, 8, 10, 8);
    root->setSpacing(6);

    // Header Bar
    auto* hdr = new QHBoxLayout();
    title_lbl_ = new QLabel(QString::fromStdString(cfg_.robot_name) + " — Ninja Robot");
    title_lbl_->setStyleSheet("font-size: 13pt; font-weight: bold; color: #00D4FF;");
    state_badge_ = new QLabel("IDLE");
    state_badge_->setStyleSheet("background: #1B2838; color: #00D4FF; padding: 4px 10px; border-radius: 10px; font-weight: bold;");

    auto* face_btn = new QPushButton("Face Display");
    connect(face_btn, &QPushButton::clicked, this, [this]() {
        if (on_toggle_face_) on_toggle_face_();
    });
    auto* wake_btn = new QPushButton("Wake");
    connect(wake_btn, &QPushButton::clicked, this, [this]() { emit_cmd("wake", 1.0); });
    auto* stop_btn = new QPushButton("STOP");
    stop_btn->setStyleSheet("background-color: #C62828; color: white; font-weight: bold;");
    connect(stop_btn, &QPushButton::clicked, this, [this]() { emit_cmd("stop"); });

    hdr->addWidget(title_lbl_);
    hdr->addStretch();
    hdr->addWidget(state_badge_);
    hdr->addWidget(face_btn);
    hdr->addWidget(wake_btn);
    hdr->addWidget(stop_btn);
    root->addLayout(hdr);

    auto* tabs = new QTabWidget(this);

    // TAB 1: Live Vision + Neck & Gesture Status
    auto* tab_vision = new QWidget();
    auto* vis_lay = new QHBoxLayout(tab_vision);
    cam_view_ = new QLabel("Waiting for Camera...");
    cam_view_->setAlignment(Qt::AlignCenter);
    cam_view_->setMinimumSize(420, 315);
    cam_view_->setStyleSheet("background: #06090F; border: 1px solid #243044; border-radius: 6px;");
    vis_lay->addWidget(cam_view_, 3);

    auto* side_col = new QVBoxLayout();
    hw_status_lbl_ = new QLabel("Initializing hardware...");
    hw_status_lbl_->setWordWrap(true);
    hw_status_lbl_->setStyleSheet("background: #141B28; padding: 8px; border-radius: 6px;");

    ultrasonic_lbl_ = new QLabel("Front Obstacle: 200 cm");
    ultrasonic_bar_ = new QProgressBar();
    ultrasonic_bar_->setRange(0, 200);
    ultrasonic_bar_->setValue(200);

    auto* quick_box = new QGridLayout();
    auto add_gesture_btn = [&](const QString& label, const std::string& gname, int r, int c) {
        auto* b = new QPushButton(label);
        connect(b, &QPushButton::clicked, this, [this, gname]() { emit_cmd("gesture", 0, 0, gname); });
        quick_box->addWidget(b, r, c);
    };
    add_gesture_btn("Hello", "hello", 0, 0);
    add_gesture_btn("Namaste", "namaste", 0, 1);
    add_gesture_btn("Wow", "wow", 1, 0);
    add_gesture_btn("Neutral", "neutral", 1, 1);

    side_col->addWidget(hw_status_lbl_);
    side_col->addWidget(ultrasonic_lbl_);
    side_col->addWidget(ultrasonic_bar_);
    side_col->addLayout(quick_box);
    side_col->addStretch();
    vis_lay->addLayout(side_col, 2);
    tabs->addTab(tab_vision, "Vision & Status");

    // TAB 2: Neck Servos & Base Drive
    auto* tab_ctrl = new QWidget();
    auto* ctrl_lay = new QHBoxLayout(tab_ctrl);

    auto* neck_col = new QVBoxLayout();
    autonomous_cb_ = new QCheckBox("Autonomous Robot Mode (Auto Track + Voice AI)");
    autonomous_cb_->setChecked(cfg_.autonomous_default);
    connect(autonomous_cb_, &QCheckBox::toggled, this, [this](bool on) {
        if (updating_sliders_) return;
        emit_cmd("autonomous", on ? 1.0 : 0.0);
    });

    patrol_cb_ = new QCheckBox("Autonomous Roam / Patrol (Obstacle Avoidance)");
    patrol_cb_->setChecked(cfg_.patrol_default);
    connect(patrol_cb_, &QCheckBox::toggled, this, [this](bool on) {
        if (updating_sliders_) return;
        emit_cmd("patrol", on ? 1.0 : 0.0);
    });

    auto_track_cb_ = new QCheckBox("Auto Face Tracking (PCA9685 Neck)");
    auto_track_cb_->setChecked(true);
    connect(auto_track_cb_, &QCheckBox::toggled, this, [this](bool on) {
        if (updating_sliders_) return;
        emit_cmd("track", on ? 1.0 : 0.0);
    });

    pan_slider_ = new QSlider(Qt::Horizontal);
    pan_slider_->setRange(static_cast<int>(cfg_.pan_min_deg), static_cast<int>(cfg_.pan_max_deg));
    pan_slider_->setValue(static_cast<int>(cfg_.pan_center_deg));
    tilt_slider_ = new QSlider(Qt::Horizontal);
    tilt_slider_->setRange(static_cast<int>(cfg_.tilt_min_deg), static_cast<int>(cfg_.tilt_max_deg));
    tilt_slider_->setValue(static_cast<int>(cfg_.tilt_center_deg));

    auto send_neck = [this]() {
        if (updating_sliders_) return;
        emit_cmd("neck", static_cast<double>(pan_slider_->value()),
                 static_cast<double>(tilt_slider_->value()));
    };
    connect(pan_slider_, &QSlider::sliderMoved, this, send_neck);
    connect(tilt_slider_, &QSlider::sliderMoved, this, send_neck);

    auto* center_btn = new QPushButton("Center Neck (90°, 75°)");
    connect(center_btn, &QPushButton::clicked, this, [this]() {
        emit_cmd("neck", cfg_.pan_center_deg, cfg_.tilt_center_deg);
    });

    tilt_invert_cb_ = new QCheckBox("Invert Tilt Direction (Flip Up/Down)");
    tilt_invert_cb_->setChecked(cfg_.tilt_invert);
    connect(tilt_invert_cb_, &QCheckBox::toggled, this, [this](bool on) {
        emit_cmd("invert_tilt", on ? 1.0 : 0.0);
    });

    auto* test_sweep_btn = new QPushButton("Test Both Neck Motors (4s Sweep)");
    test_sweep_btn->setStyleSheet("background-color: #00796B; font-weight: bold;");
    connect(test_sweep_btn, &QPushButton::clicked, this, [this]() {
        emit_cmd("test_neck");
    });

    neck_col->addWidget(autonomous_cb_);
    neck_col->addWidget(patrol_cb_);
    neck_col->addWidget(auto_track_cb_);
    neck_col->addWidget(tilt_invert_cb_);
    neck_col->addWidget(new QLabel("Neck Pan (Left / Right)"));
    neck_col->addWidget(pan_slider_);
    neck_col->addWidget(new QLabel("Neck Tilt (Up / Down)"));
    neck_col->addWidget(tilt_slider_);
    neck_col->addWidget(center_btn);
    neck_col->addWidget(test_sweep_btn);
    neck_col->addStretch();
    ctrl_lay->addLayout(neck_col, 1);

    auto* drive_grid = new QGridLayout();
    auto add_mv = [&](const QString& lbl, const std::string& dir, int r, int c) {
        auto* b = new QPushButton(lbl);
        b->setMinimumHeight(55);
        connect(b, &QPushButton::clicked, this, [this, dir]() { emit_cmd("move", 0, 0, dir); });
        drive_grid->addWidget(b, r, c);
    };
    add_mv("Forward (~2ft)", "forward", 0, 1);
    add_mv("Left 90°", "left", 1, 0);
    add_mv("STOP", "stop", 1, 1);
    add_mv("Right 90°", "right", 1, 2);
    add_mv("Backward", "backward", 2, 1);
    ctrl_lay->addLayout(drive_grid, 1);
    tabs->addTab(tab_ctrl, "Neck & Drive");

    // TAB 3: Face Recognition Enrollment
    auto* tab_faces = new QWidget();
    auto* face_lay = new QVBoxLayout(tab_faces);
    auto* enroll_row = new QHBoxLayout();
    enroll_name_edit_ = new QLineEdit();
    enroll_name_edit_->setPlaceholderText("Enter person name (e.g., Rajkumar)");
    auto* enroll_btn = new QPushButton("Enroll Live Face");
    enroll_btn->setStyleSheet("background-color: #00796B; font-weight: bold;");
    connect(enroll_btn, &QPushButton::clicked, this, [this]() {
        if (!on_enroll_) return;
        const std::string name = enroll_name_edit_->text().trimmed().toStdString();
        auto [ok, msg] = on_enroll_(name);
        enroll_status_lbl_->setText(QString::fromStdString(msg));
        if (ok) enroll_name_edit_->clear();
    });
    enroll_row->addWidget(enroll_name_edit_);
    enroll_row->addWidget(enroll_btn);
    enroll_status_lbl_ = new QLabel("Look at the head camera and click Enroll Live Face.");
    faces_list_ = new QListWidget();
    auto* del_btn = new QPushButton("Delete Selected Face");
    connect(del_btn, &QPushButton::clicked, this, [this]() {
        auto* item = faces_list_->currentItem();
        if (item && on_delete_face_) {
            on_delete_face_(item->text().toStdString());
        }
    });
    face_lay->addLayout(enroll_row);
    face_lay->addWidget(enroll_status_lbl_);
    face_lay->addWidget(faces_list_);
    face_lay->addWidget(del_btn);
    tabs->addTab(tab_faces, "Face Recognition");

    // TAB 4: AI Chat & Transcript
    auto* tab_chat = new QWidget();
    auto* chat_lay = new QVBoxLayout(tab_chat);
    transcript_box_ = new QTextEdit();
    transcript_box_->setReadOnly(true);
    auto* send_row = new QHBoxLayout();
    prompt_edit_ = new QLineEdit();
    prompt_edit_->setPlaceholderText("Type a prompt to test Together AI + Microsoft Female Voice...");
    auto* send_btn = new QPushButton("Ask / Speak");
    auto submit_fn = [this]() {
        const std::string txt = prompt_edit_->text().trimmed().toStdString();
        if (!txt.empty() && on_prompt_) {
            on_prompt_(txt);
            prompt_edit_->clear();
        }
    };
    connect(send_btn, &QPushButton::clicked, this, submit_fn);
    connect(prompt_edit_, &QLineEdit::returnPressed, this, submit_fn);
    send_row->addWidget(prompt_edit_);
    send_row->addWidget(send_btn);
    chat_lay->addWidget(transcript_box_);
    chat_lay->addLayout(send_row);
    tabs->addTab(tab_chat, "AI Voice Chat");

    root->addWidget(tabs, 1);
}

void ChestDashboard::update_frame_and_telemetry(const cv::Mat& annotated_bgr,
                                                const TelemetrySnapshot& snap,
                                                const std::vector<TranscriptEntry>& transcript) {
    QString badge = QString::fromStdString(snap.state);
    if (!snap.active_user.empty()) {
        badge += " (" + QString::fromStdString(snap.active_user) + ")";
    }
    state_badge_->setText(badge);

    if (!annotated_bgr.empty()) {
        cv::Mat rgb;
        cv::cvtColor(annotated_bgr, rgb, cv::COLOR_BGR2RGB);
        QImage img(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
        cam_view_->setPixmap(QPixmap::fromImage(img).scaled(
            cam_view_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }

    QString hw = QString("Mode: %1 (%2)\nPCA9685: %3\n%4 Base: %5\nHC-SR04: %6\nHC-05 BT: %7\nCamera: %8 (%9/%10 FPS)\nPan/Tilt: %11° / %12°\nGesture: %13")
                     .arg(snap.autonomous_mode ? "AUTONOMOUS" : "MANUAL")
                     .arg(QString::fromStdString(snap.autonomous_phase))
                     .arg(snap.pca_hw ? "Hardware" : "Simulated")
                     .arg(QString::fromStdString(snap.motor_driver.empty() ? "ZK-5AD" : snap.motor_driver))
                     .arg(snap.l298n_hw ? "Hardware" : "Simulated")
                     .arg(snap.hcsr04_hw ? "Hardware" : "Simulated")
                     .arg(snap.hc05_hw ? "Connected" : "Waiting UART")
                     .arg(snap.camera_open ? "Live" : "Searching...")
                     .arg(snap.camera_fps, 0, 'f', 1)
                     .arg(snap.tracking_fps, 0, 'f', 1)
                     .arg(snap.pan_deg, 0, 'f', 1)
                     .arg(snap.tilt_deg, 0, 'f', 1)
                     .arg(QString::fromStdString(snap.hand_gesture));
    hw_status_lbl_->setText(hw);

    int dist_i = std::clamp(static_cast<int>(std::round(snap.distance_cm)), 0, 200);
    ultrasonic_lbl_->setText(QString("Front Obstacle: %1 cm %2")
                                 .arg(snap.distance_cm, 0, 'f', 1)
                                 .arg(snap.obstacle ? "[BLOCKED]" : ""));
    ultrasonic_bar_->setValue(dist_i);

    updating_sliders_ = true;
    autonomous_cb_->setChecked(snap.autonomous_mode);
    patrol_cb_->setChecked(snap.patrol_active);
    auto_track_cb_->setChecked(snap.auto_track);
    pan_slider_->setValue(static_cast<int>(std::round(snap.pan_deg)));
    tilt_slider_->setValue(static_cast<int>(std::round(snap.tilt_deg)));
    updating_sliders_ = false;

    if (faces_list_->count() != static_cast<int>(snap.enrolled_faces.size())) {
        faces_list_->clear();
        for (const auto& f : snap.enrolled_faces) {
            faces_list_->addItem(QString::fromStdString(f));
        }
    }

    QString html;
    for (const auto& entry : transcript) {
        const QString who = QString::fromStdString(entry.speaker).toHtmlEscaped();
        const QString msg = QString::fromStdString(entry.text).toHtmlEscaped();
        html += QString("<b>%1:</b> %2<br>").arg(who, msg);
    }
    if (transcript_box_->toHtml() != html && !transcript.empty()) {
        transcript_box_->setHtml(html);
        auto bar = transcript_box_->verticalScrollBar();
        if (bar) bar->setValue(bar->maximum());
    }
}

}  // namespace ninja_robot
