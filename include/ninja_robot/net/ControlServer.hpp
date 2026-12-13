#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/BluetoothHC05.hpp"

namespace ninja_robot {

struct RemoteTranscriptLine {
    std::string speaker;
    std::string text;
};

struct TelemetrySnapshot {
    std::string robot_name;
    std::string state;
    std::string active_user;
    std::string hand_gesture;
    double pan_deg = 90.0;
    double tilt_deg = 90.0;
    bool auto_track = true;
    bool autonomous_mode = true;
    bool patrol_active = false;
    std::string autonomous_phase = "standby";
    double distance_cm = 200.0;
    bool obstacle = false;
    double left_speed = 0.0;
    double right_speed = 0.0;
    std::string motion_state = "stopped";
    std::string motor_driver = "ZK-5AD";
    bool pca_hw = false;
    bool l298n_hw = false;
    bool hcsr04_hw = false;
    bool hc05_hw = false;
    bool camera_open = false;
    double camera_fps = 0.0;
    double tracking_fps = 0.0;
    std::vector<std::string> enrolled_faces;
    std::vector<RemoteTranscriptLine> transcript;
};

class ControlServer {
public:
    explicit ControlServer(const RobotConfig& cfg);
    ~ControlServer();

    bool start();
    void stop();

    void update_telemetry(const TelemetrySnapshot& snap);
    void update_preview_frame(const cv::Mat& frame_bgr);

    void set_command_callback(std::function<void(const RemoteCommand&)> cb) { on_cmd_ = std::move(cb); }
    void set_enroll_callback(std::function<std::pair<bool, std::string>(const std::string&)> cb) {
        on_enroll_ = std::move(cb);
    }
    void set_delete_face_callback(std::function<bool(const std::string&)> cb) {
        on_delete_face_ = std::move(cb);
    }

private:
    void accept_loop();
    void handle_client(int client_fd);

    const RobotConfig& cfg_;
    int listen_fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread accept_thread_;

    mutable std::mutex data_mu_;
    TelemetrySnapshot snapshot_;
    std::vector<uint8_t> latest_jpeg_;

    std::function<void(const RemoteCommand&)> on_cmd_;
    std::function<std::pair<bool, std::string>(const std::string&)> on_enroll_;
    std::function<bool(const std::string&)> on_delete_face_;
};

}  // namespace ninja_robot
