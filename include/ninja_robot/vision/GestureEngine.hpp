#pragma once

#include <chrono>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

enum class HandGestureType {
    None,
    OpenPalm,   // Hello / Wave
    Victory,    // Wow
    ThumbsUp,   // Namaste / Confirm
    Fist,       // Stop
    PointLeft,  // Nudge left
    PointRight  // Nudge right
};

struct GestureResult {
    bool hand_detected = false;
    cv::Rect hand_bbox;
    std::vector<cv::Point2f> landmarks_2d;
    HandGestureType raw_gesture = HandGestureType::None;
    HandGestureType triggered_gesture = HandGestureType::None;
    std::string label;
    float confidence = 0.0f;
};

std::string gesture_to_string(HandGestureType g);

class GestureEngine {
public:
    explicit GestureEngine(const RobotConfig& cfg);

    bool init();
    bool is_ready() const { return ready_; }

    GestureResult analyze(const cv::Mat& frame_bgr);

private:
    struct PalmDet {
        cv::Rect2f bbox;
        std::vector<cv::Point2f> landmarks;  // 7 points
        float score = 0.0f;
    };

    std::vector<PalmDet> detect_palms(const cv::Mat& frame_bgr);
    bool estimate_handpose(const cv::Mat& frame_bgr, const PalmDet& palm,
                           std::vector<cv::Point2f>& out_pts,
                           std::vector<cv::Point3f>& out_world,
                           cv::Rect& out_bbox, float& out_conf);
    HandGestureType classify_landmarks(const std::vector<cv::Point2f>& pts) const;

    const RobotConfig& cfg_;
    cv::dnn::Net palm_net_;
    cv::dnn::Net hand_net_;
    std::vector<cv::Point2f> anchors_;
    bool ready_ = false;

    HandGestureType hold_candidate_ = HandGestureType::None;
    int hold_count_ = 0;
    std::chrono::steady_clock::time_point last_trigger_;
};

}  // namespace ninja_robot
