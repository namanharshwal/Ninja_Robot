#pragma once

#include <QCheckBox>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTabWidget>
#include <QTextEdit>
#include <QWidget>
#include <functional>
#include <opencv2/opencv.hpp>

#include "ninja_robot/ai/ConversationManager.hpp"
#include "ninja_robot/hardware/BluetoothHC05.hpp"
#include "ninja_robot/net/ControlServer.hpp"

namespace ninja_robot {

class ChestDashboard : public QWidget {
    Q_OBJECT
public:
    explicit ChestDashboard(const RobotConfig& cfg, QWidget* parent = nullptr);

    void update_frame_and_telemetry(const cv::Mat& annotated_bgr,
                                    const TelemetrySnapshot& snap,
                                    const std::vector<TranscriptEntry>& transcript);

    void set_command_callback(std::function<void(const RemoteCommand&)> cb) { on_cmd_ = std::move(cb); }
    void set_enroll_callback(std::function<std::pair<bool, std::string>(const std::string&)> cb) {
        on_enroll_ = std::move(cb);
    }
    void set_delete_face_callback(std::function<bool(const std::string&)> cb) {
        on_delete_face_ = std::move(cb);
    }
    void set_prompt_callback(std::function<void(const std::string&)> cb) { on_prompt_ = std::move(cb); }
    void set_face_toggle_callback(std::function<void()> cb) { on_toggle_face_ = std::move(cb); }

private:
    void build_ui();
    void emit_cmd(const std::string& type, double a = 0.0, double b = 0.0, const std::string& text = "");

    const RobotConfig& cfg_;
    QLabel* title_lbl_ = nullptr;
    QLabel* state_badge_ = nullptr;
    QLabel* cam_view_ = nullptr;
    QLabel* hw_status_lbl_ = nullptr;
    QLabel* ultrasonic_lbl_ = nullptr;
    QProgressBar* ultrasonic_bar_ = nullptr;
    QSlider* pan_slider_ = nullptr;
    QSlider* tilt_slider_ = nullptr;
    QCheckBox* auto_track_cb_ = nullptr;
    QCheckBox* autonomous_cb_ = nullptr;
    QCheckBox* patrol_cb_ = nullptr;
    QCheckBox* tilt_invert_cb_ = nullptr;

    QLineEdit* enroll_name_edit_ = nullptr;
    QLabel* enroll_status_lbl_ = nullptr;
    QListWidget* faces_list_ = nullptr;

    QTextEdit* transcript_box_ = nullptr;
    QLineEdit* prompt_edit_ = nullptr;

    std::function<void(const RemoteCommand&)> on_cmd_;
    std::function<std::pair<bool, std::string>(const std::string&)> on_enroll_;
    std::function<bool(const std::string&)> on_delete_face_;
    std::function<void(const std::string&)> on_prompt_;
    std::function<void()> on_toggle_face_;
    bool updating_sliders_ = false;
};

}  // namespace ninja_robot
