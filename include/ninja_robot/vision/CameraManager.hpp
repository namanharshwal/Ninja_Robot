#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <thread>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

class CameraManager {
public:
    explicit CameraManager(const RobotConfig& cfg);
    ~CameraManager();

    CameraManager(const CameraManager&) = delete;
    CameraManager& operator=(const CameraManager&) = delete;

    bool start();
    void stop();

    bool is_running() const { return running_.load(); }
    bool is_camera_open() const { return camera_open_.load(); }
    uint64_t frame_seq() const { return frame_seq_.load(); }
    bool get_latest_frame(cv::Mat& out_bgr, uint64_t& out_seq) const;

private:
    void capture_loop();

    const RobotConfig& cfg_;
    cv::VideoCapture cap_;
    mutable std::mutex mu_;
    cv::Mat latest_frame_;
    std::atomic<uint64_t> frame_seq_{0};
    std::atomic<bool> running_{false};
    std::atomic<bool> camera_open_{false};
    std::thread worker_;
};

}  // namespace ninja_robot
