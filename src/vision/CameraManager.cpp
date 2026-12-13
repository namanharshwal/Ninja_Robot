#include "ninja_robot/vision/CameraManager.hpp"

#include <chrono>
#include <fstream>
#include <iostream>
#include <sys/stat.h>

namespace ninja_robot {

namespace {
bool is_usb_capture_node(int idx) {
    struct stat st{};
    std::string dev = "/dev/video" + std::to_string(idx);
    if (::stat(dev.c_str(), &st) != 0) return false;
    std::ifstream name_f("/sys/class/video4linux/video" + std::to_string(idx) + "/name");
    std::string name;
    if (std::getline(name_f, name)) {
        if (name.find("bcm2835") != std::string::npos || name.find("unicam") != std::string::npos) {
            return false;
        }
    }
    return true;
}

int find_available_video_index(int preferred) {
    if (is_usb_capture_node(preferred)) return preferred;
    for (int idx = 0; idx <= 8; ++idx) {
        if (is_usb_capture_node(idx)) return idx;
    }
    return -1;
}
}  // namespace

CameraManager::CameraManager(const RobotConfig& cfg) : cfg_(cfg) {}

CameraManager::~CameraManager() {
    stop();
}

bool CameraManager::start() {
    if (running_.load()) return true;
    running_.store(true);
    worker_ = std::thread(&CameraManager::capture_loop, this);
    return true;
}

void CameraManager::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
    if (cap_.isOpened()) {
        cap_.release();
    }
    camera_open_.store(false);
}

bool CameraManager::get_latest_frame(cv::Mat& out_bgr, uint64_t& out_seq) const {
    std::lock_guard<std::mutex> lock(mu_);
    if (latest_frame_.empty()) return false;
    latest_frame_.copyTo(out_bgr);
    out_seq = frame_seq_.load();
    return true;
}

void CameraManager::capture_loop() {
    bool logged_missing = false;
    while (running_.load()) {
        if (!cap_.isOpened()) {
            const int vid_idx = find_available_video_index(cfg_.camera_index);
            if (vid_idx < 0) {
                camera_open_.store(false);
                if (!logged_missing) {
                    std::cerr << "[Camera] Waiting for USB camera (/dev/video0..8)...\n";
                    logged_missing = true;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }
            cap_.open(vid_idx, cv::CAP_V4L2);
            if (!cap_.isOpened()) {
                cap_.open(vid_idx);
            }
            if (cap_.isOpened()) {
                logged_missing = false;
                if (cfg_.camera_width <= 640 && cfg_.camera_height <= 480) {
                    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
                } else {
                    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
                }
                cap_.set(cv::CAP_PROP_FRAME_WIDTH, cfg_.camera_width);
                cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cfg_.camera_height);
                cap_.set(cv::CAP_PROP_FPS, cfg_.camera_fps);
                cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
                camera_open_.store(true);
                std::cout << "[Camera] Opened /dev/video" << vid_idx << " ("
                          << cap_.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
                          << cap_.get(cv::CAP_PROP_FRAME_HEIGHT) << ")\n";
            } else {
                camera_open_.store(false);
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }
        }

        cv::Mat frame;
        bool ok = false;
        try {
            ok = cap_.read(frame);
        } catch (const cv::Exception& ex) {
            std::cerr << "[Camera] Frame decode exception (skipping frame): " << ex.what() << "\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            continue;
        }
        if (!ok || frame.empty()) {
            camera_open_.store(false);
            cap_.release();
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            continue;
        }

        if (cfg_.camera_flip_h) {
            cv::flip(frame, frame, 1);
        }

        {
            std::lock_guard<std::mutex> lock(mu_);
            latest_frame_ = std::move(frame);
        }
        frame_seq_.fetch_add(1);
    }
}

}  // namespace ninja_robot
