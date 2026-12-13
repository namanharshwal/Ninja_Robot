#include "ninja_robot/vision/CameraManager.hpp"

#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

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
    // UVC cameras expose index=0 for video capture and index=1 for metadata
    std::ifstream idx_f("/sys/class/video4linux/video" + std::to_string(idx) + "/index");
    std::string v4l_idx;
    if (std::getline(idx_f, v4l_idx) && !v4l_idx.empty() && v4l_idx[0] != '0') {
        return false;
    }
    return true;
}

int find_available_video_index(int preferred, int start_offset = 0) {
    if (start_offset == 0 && is_usb_capture_node(preferred)) return preferred;
    for (int k = 0; k <= 8; ++k) {
        const int idx = (start_offset + k) % 9;
        if (is_usb_capture_node(idx)) return idx;
    }
    return -1;
}
void lock_uvc_constant_fps(int idx) {
    const std::string dev = "/dev/video" + std::to_string(idx);
    int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return;
    v4l2_control ctrl{};
    ctrl.id = V4L2_CID_EXPOSURE_AUTO_PRIORITY;
    ctrl.value = 0;  // Keep full 30 FPS even in indoor lighting
    (void)::ioctl(fd, VIDIOC_S_CTRL, &ctrl);
    ::close(fd);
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
    frame_cv_.notify_all();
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

bool CameraManager::wait_for_frame(cv::Mat& out_bgr, uint64_t last_seq,
                                   uint64_t& out_seq, int timeout_ms) const {
    std::unique_lock<std::mutex> lock(mu_);
    frame_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() {
        return !running_.load() || frame_seq_.load() != last_seq;
    });
    if (!running_.load() || latest_frame_.empty()) return false;
    out_seq = frame_seq_.load();
    if (out_seq == last_seq) return false;
    latest_frame_.copyTo(out_bgr);
    return true;
}

void CameraManager::capture_loop() {
    bool logged_missing = false;
    int probe_offset = 0;
    while (running_.load()) {
        if (!cap_.isOpened()) {
            const int vid_idx = find_available_video_index(cfg_.camera_index, probe_offset);
            if (vid_idx < 0) {
                camera_open_.store(false);
                if (!logged_missing) {
                    std::cerr << "[Camera] Waiting for USB camera (/dev/video0..8)...\n";
                    logged_missing = true;
                }
                probe_offset = 0;
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }
            cap_.open(vid_idx, cv::CAP_V4L2);
            if (!cap_.isOpened()) {
                cap_.open(vid_idx);
            }
            if (cap_.isOpened()) {
                logged_missing = false;
                cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
                cap_.set(cv::CAP_PROP_FRAME_WIDTH, cfg_.camera_width);
                cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cfg_.camera_height);
                cap_.set(cv::CAP_PROP_FPS, cfg_.camera_fps);
                cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
                lock_uvc_constant_fps(vid_idx);
                camera_open_.store(true);
                std::cout << "[Camera] Opened /dev/video" << vid_idx << " ("
                          << cap_.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
                          << cap_.get(cv::CAP_PROP_FRAME_HEIGHT) << " @ "
                          << cap_.get(cv::CAP_PROP_FPS) << " FPS, constant-FPS lock ON)\n";
            } else {
                camera_open_.store(false);
                probe_offset = (vid_idx + 1) % 9;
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
            probe_offset = (probe_offset + 1) % 9;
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
        frame_cv_.notify_all();

        static auto fps_t0 = std::chrono::steady_clock::now();
        static int fps_cnt = 0;
        ++fps_cnt;
        const auto now_fps = std::chrono::steady_clock::now();
        const double elapsed_s = std::chrono::duration<double>(now_fps - fps_t0).count();
        if (elapsed_s >= 2.0) {
            fps_.store(static_cast<double>(fps_cnt) / elapsed_s);
            fps_cnt = 0;
            fps_t0 = now_fps;
        }
    }
}

void lock_uvc_constant_fps(int idx) {
    const std::string dev = "/dev/video" + std::to_string(idx);
    int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) return;
    v4l2_control ctrl{};
    ctrl.id = V4L2_CID_EXPOSURE_AUTO_PRIORITY;
    ctrl.value = 0;  // Keep full 30 FPS even in indoor lighting
    (void)::ioctl(fd, VIDIOC_S_CTRL, &ctrl);
    ::close(fd);
}
}  // namespace ninja_robot
