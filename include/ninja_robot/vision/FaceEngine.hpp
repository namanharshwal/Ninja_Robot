#pragma once

#include <chrono>
#include <mutex>
#include <opencv2/objdetect.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

struct FaceMatch {
    cv::Rect bbox;
    float det_score = 0.0f;
    std::string name;        // Empty if unknown
    float similarity = 0.0f; // Cosine similarity if matched
    std::vector<cv::Point2f> keypoints;
};

struct FaceAnalysisResult {
    bool has_human = false;
    std::vector<FaceMatch> faces;
    int primary_index = -1;
    double norm_err_x = 0.0;
    double norm_err_y = 0.0;
    std::string recognized_name;
};

struct EnrolledFace {
    std::string name;
    std::vector<float> embedding;
};

class FaceEngine {
public:
    explicit FaceEngine(const RobotConfig& cfg);

    bool init();
    bool is_ready() const { return ready_; }

    FaceAnalysisResult analyze(const cv::Mat& frame_bgr, bool run_recognition = true);

    // Enrolls largest face in the supplied frame
    bool enroll_face(const std::string& name, const cv::Mat& frame_bgr, std::string& out_error);
    bool delete_face(const std::string& name);
    std::vector<std::string> list_enrolled_names() const;

private:
    bool load_database();
    bool save_database() const;
    std::pair<std::string, float> match_embedding(const cv::Mat& feat) const;

    const RobotConfig& cfg_;
    cv::Ptr<cv::FaceDetectorYN> detector_;
    cv::Ptr<cv::FaceRecognizerSF> recognizer_;
    cv::Size last_input_size_{0, 0};

    mutable std::mutex engine_mu_;
    mutable std::mutex db_mu_;
    std::vector<EnrolledFace> db_;
    bool ready_ = false;
    bool prev_has_human_ = false;
    std::string cached_name_;
    float cached_sim_ = 0.0f;
    cv::Rect cached_bbox_;
    std::chrono::steady_clock::time_point cached_at_{};
    std::chrono::steady_clock::time_point last_face_seen_at_{};
};

}  // namespace ninja_robot
