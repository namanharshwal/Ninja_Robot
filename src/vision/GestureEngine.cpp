#include "ninja_robot/vision/GestureEngine.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>

namespace fs = std::filesystem;

namespace ninja_robot {
namespace {

constexpr float kPi = 3.14159265358979323846f;

std::vector<cv::Point2f> generate_mediapipe_palm_anchors() {
    std::vector<cv::Point2f> anchors;
    anchors.reserve(2016);
    // Layer 0: 24x24 grid, 2 anchors/cell (1152)
    for (int y = 0; y < 24; ++y) {
        const float cy = (static_cast<float>(y) + 0.5f) / 24.0f;
        for (int x = 0; x < 24; ++x) {
            const float cx = (static_cast<float>(x) + 0.5f) / 24.0f;
            anchors.emplace_back(cx, cy);
            anchors.emplace_back(cx, cy);
        }
    }
    // Layer 1: 12x12 grid, 6 anchors/cell (864)
    for (int y = 0; y < 12; ++y) {
        const float cy = (static_cast<float>(y) + 0.5f) / 12.0f;
        for (int x = 0; x < 12; ++x) {
            const float cx = (static_cast<float>(x) + 0.5f) / 12.0f;
            for (int k = 0; k < 6; ++k) {
                anchors.emplace_back(cx, cy);
            }
        }
    }
    return anchors;
}

float dist2d(const cv::Point2f& a, const cv::Point2f& b) {
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

}  // namespace

std::string gesture_to_string(HandGestureType g) {
    switch (g) {
        case HandGestureType::OpenPalm: return "open_palm";
        case HandGestureType::Victory: return "victory";
        case HandGestureType::ThumbsUp: return "thumbs_up";
        case HandGestureType::Fist: return "fist";
        case HandGestureType::PointLeft: return "point_left";
        case HandGestureType::PointRight: return "point_right";
        default: return "none";
    }
}

GestureEngine::GestureEngine(const RobotConfig& cfg)
    : cfg_(cfg),
      last_trigger_(std::chrono::steady_clock::now() - std::chrono::seconds(10)) {}

bool GestureEngine::init() {
    if (!fs::exists(cfg_.palm_model) || !fs::exists(cfg_.handpose_model)) {
        std::cerr << "[GestureEngine] Missing palm/handpose ONNX models; gesture control disabled\n";
        return false;
    }
    try {
        palm_net_ = cv::dnn::readNet(cfg_.palm_model);
        palm_net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        palm_net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);

        hand_net_ = cv::dnn::readNet(cfg_.handpose_model);
        hand_net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        hand_net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);

        anchors_ = generate_mediapipe_palm_anchors();
        ready_ = true;
        std::cout << "[GestureEngine] MediaPipe Palm + HandPose ONNX initialized\n";
        return true;
    } catch (const cv::Exception& ex) {
        std::cerr << "[GestureEngine] Init failed: " << ex.what() << "\n";
        return false;
    }
}

std::vector<GestureEngine::PalmDet> GestureEngine::detect_palms(const cv::Mat& frame_bgr) {
    const int in_w = 192;
    const int in_h = 192;
    const float ratio = std::min(static_cast<float>(in_w) / frame_bgr.cols,
                                 static_cast<float>(in_h) / frame_bgr.rows);
    cv::Size ratio_size(static_cast<int>(frame_bgr.cols * ratio),
                        static_cast<int>(frame_bgr.rows * ratio));
    cv::Mat resized;
    cv::resize(frame_bgr, resized, ratio_size);

    const int pad_h = in_h - ratio_size.height;
    const int pad_w = in_w - ratio_size.width;
    const int left = pad_w / 2;
    const int top = pad_h / 2;
    cv::Mat padded;
    cv::copyMakeBorder(resized, padded, top, pad_h - top, left, pad_w - left,
                       cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

    cv::dnn::Image2BlobParams params;
    params.datalayout = cv::dnn::DNN_LAYOUT_NHWC;
    params.ddepth = CV_32F;
    params.mean = cv::Scalar::all(0);
    params.scalefactor = cv::Scalar::all(1.0 / 255.0);
    params.size = cv::Size(in_w, in_h);
    params.swapRB = true;
    params.paddingmode = cv::dnn::DNN_PMODE_NULL;

    cv::Mat blob = cv::dnn::blobFromImageWithParams(padded, params);
    palm_net_.setInput(blob);
    std::vector<cv::Mat> outputs;
    palm_net_.forward(outputs, palm_net_.getUnconnectedOutLayersNames());
    if (outputs.size() < 2) return {};

    // Ensure scores tensor has 1 col and regressors has 18 cols
    cv::Mat reg_raw = (outputs[0].total() / 18 == 2016) ? outputs[0] : outputs[1];
    cv::Mat scr_raw = (outputs[0].total() / 18 == 2016) ? outputs[1] : outputs[0];
    cv::Mat boxes = reg_raw.reshape(1, 2016);
    cv::Mat scores = scr_raw.reshape(1, 2016);

    const float scale = static_cast<float>(std::max(frame_bgr.cols, frame_bgr.rows));
    const float bias_x = static_cast<float>(left) / ratio;
    const float bias_y = static_cast<float>(top) / ratio;

    std::vector<float> score_vec;
    std::vector<cv::Rect2d> box_vec;
    std::vector<PalmDet> candidates;

    for (int i = 0; i < 2016; ++i) {
        const float raw_s = std::clamp(scores.at<float>(i, 0), -40.0f, 40.0f);
        const float prob = 1.0f / (1.0f + std::exp(-raw_s));
        if (prob < 0.72f) continue;

        const cv::Point2f anchor = anchors_[static_cast<size_t>(i)];
        const float cx = boxes.at<float>(i, 0) / in_w;
        const float cy = boxes.at<float>(i, 1) / in_h;
        const float w = boxes.at<float>(i, 2) / in_w;
        const float h = boxes.at<float>(i, 3) / in_h;

        const float x1 = (cx - w * 0.5f + anchor.x) * scale - bias_x;
        const float y1 = (cy - h * 0.5f + anchor.y) * scale - bias_y;
        const float x2 = (cx + w * 0.5f + anchor.x) * scale - bias_x;
        const float y2 = (cy + h * 0.5f + anchor.y) * scale - bias_y;
        if ((x2 - x1) < 28.0f || (y2 - y1) < 28.0f) continue;

        PalmDet det;
        det.bbox = cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
        det.score = prob;
        det.landmarks.reserve(7);
        for (int k = 0; k < 7; ++k) {
            float lx = (boxes.at<float>(i, 4 + 2 * k) / in_w + anchor.x) * scale - bias_x;
            float ly = (boxes.at<float>(i, 5 + 2 * k) / in_h + anchor.y) * scale - bias_y;
            det.landmarks.emplace_back(lx, ly);
        }
        score_vec.push_back(prob);
        box_vec.emplace_back(x1, y1, x2 - x1, y2 - y1);
        candidates.push_back(std::move(det));
    }

    std::vector<int> keep;
    cv::dnn::NMSBoxes(box_vec, score_vec, 0.72f, 0.30f, keep);
    std::vector<PalmDet> final_dets;
    for (int idx : keep) {
        final_dets.push_back(candidates[static_cast<size_t>(idx)]);
    }
    return final_dets;
}

bool GestureEngine::estimate_handpose(const cv::Mat& frame_bgr, const PalmDet& palm,
                                      std::vector<cv::Point2f>& out_pts,
                                      std::vector<cv::Point3f>& out_world,
                                      cv::Rect& out_bbox, float& out_conf) {
    auto crop_and_pad = [](const cv::Mat& img, cv::Point2f tl, cv::Point2f br,
                           bool for_rot, cv::Point2f& out_bias,
                           cv::Point2f& out_tl, cv::Point2f& out_br) -> cv::Mat {
        const cv::Point2f wh = br - tl;
        if (for_rot) {
            const cv::Point2f center = (tl + br) * 0.5f;
            const cv::Point2f half = wh * 2.0f;  // enlarge 4.0 / 2
            tl = center - half;
            br = center + half;
        } else {
            const cv::Point2f shift(0.0f, -0.4f * wh.y);
            tl += shift;
            br += shift;
            const cv::Point2f center = (tl + br) * 0.5f;
            const cv::Point2f half = wh * 1.5f;  // enlarge 3.0 / 2
            tl = center - half;
            br = center + half;
        }
        int x1 = std::clamp(static_cast<int>(tl.x), 0, img.cols - 1);
        int y1 = std::clamp(static_cast<int>(tl.y), 0, img.rows - 1);
        int x2 = std::clamp(static_cast<int>(br.x), x1 + 1, img.cols);
        int y2 = std::clamp(static_cast<int>(br.y), y1 + 1, img.rows);
        cv::Mat cropped = img(cv::Rect(x1, y1, x2 - x1, y2 - y1));

        int side_len = for_rot
                           ? static_cast<int>(std::hypot(cropped.cols, cropped.rows))
                           : std::max(cropped.cols, cropped.rows);
        side_len = std::max(side_len, 16);
        int pad_h = std::max(0, side_len - cropped.rows);
        int pad_w = std::max(0, side_len - cropped.cols);
        int left = pad_w / 2;
        int top = pad_h / 2;
        cv::Mat padded;
        cv::copyMakeBorder(cropped, padded, top, pad_h - top, left, pad_w - left,
                           cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
        out_bias = cv::Point2f(static_cast<float>(x1 - left), static_cast<float>(y1 - top));
        out_tl = cv::Point2f(static_cast<float>(x1), static_cast<float>(y1));
        out_br = cv::Point2f(static_cast<float>(x2), static_cast<float>(y2));
        return padded;
    };

    cv::Point2f tl0(palm.bbox.x, palm.bbox.y);
    cv::Point2f br0(palm.bbox.x + palm.bbox.width, palm.bbox.y + palm.bbox.height);
    cv::Point2f bias1, dummy_tl, dummy_br;
    cv::Mat pre_crop = crop_and_pad(frame_bgr, tl0, br0, true, bias1, dummy_tl, dummy_br);
    if (pre_crop.empty()) return false;

    const cv::Point2f palm_center = (tl0 + br0) * 0.5f - bias1;
    const cv::Point2f p1 = palm.landmarks[0] - bias1;
    const cv::Point2f p2 = palm.landmarks[2] - bias1;
    float radians = kPi * 0.5f - std::atan2(-(p2.y - p1.y), p2.x - p1.x);
    radians -= 2.0f * kPi * std::floor((radians + kPi) / (2.0f * kPi));
    const double angle_deg = radians * 180.0 / kPi;

    cv::Mat rot_mat = cv::getRotationMatrix2D(palm_center, angle_deg, 1.0);
    cv::Mat rotated;
    cv::warpAffine(pre_crop, rotated, rot_mat, pre_crop.size());

    // Transform 7 palm landmarks to rotated space
    float min_x = 1e9f, min_y = 1e9f, max_x = -1e9f, max_y = -1e9f;
    for (const auto& lm : palm.landmarks) {
        cv::Point2f p = lm - bias1;
        float rx = static_cast<float>(rot_mat.at<double>(0, 0) * p.x +
                                      rot_mat.at<double>(0, 1) * p.y +
                                      rot_mat.at<double>(0, 2));
        float ry = static_cast<float>(rot_mat.at<double>(1, 0) * p.x +
                                      rot_mat.at<double>(1, 1) * p.y +
                                      rot_mat.at<double>(1, 2));
        min_x = std::min(min_x, rx);
        min_y = std::min(min_y, ry);
        max_x = std::max(max_x, rx);
        max_y = std::max(max_y, ry);
    }

    cv::Point2f dummy_b2, rot_tl, rot_br;
    cv::Mat hand_crop = crop_and_pad(rotated, cv::Point2f(min_x, min_y),
                                     cv::Point2f(max_x, max_y), false, dummy_b2, rot_tl, rot_br);
    if (hand_crop.empty()) return false;

    cv::dnn::Image2BlobParams hparams;
    hparams.datalayout = cv::dnn::DNN_LAYOUT_NHWC;
    hparams.ddepth = CV_32F;
    hparams.mean = cv::Scalar::all(0);
    hparams.scalefactor = cv::Scalar::all(1.0 / 255.0);
    hparams.size = cv::Size(224, 224);
    hparams.swapRB = true;
    hparams.paddingmode = cv::dnn::DNN_PMODE_NULL;

    cv::Mat resized_hand;
    cv::resize(hand_crop, resized_hand, cv::Size(224, 224), 0, 0, cv::INTER_AREA);
    cv::Mat blob = cv::dnn::blobFromImageWithParams(resized_hand, hparams);

    hand_net_.setInput(blob);
    std::vector<cv::Mat> outs;
    hand_net_.forward(outs, hand_net_.getUnconnectedOutLayersNames());
    if (outs.size() < 4) return false;

    out_conf = outs[1].reshape(1, 1).at<float>(0, 0);
    if (out_conf < 0.84f) return false;

    cv::Mat lm_mat = outs[0].reshape(1, 21);
    const float scale_fac = std::max((rot_br.x - rot_tl.x) / 224.0f,
                                     (rot_br.y - rot_tl.y) / 224.0f);

    cv::Mat inv_rot = cv::getRotationMatrix2D(palm_center, -angle_deg, 1.0);
    // Compute rotated crop center in rotated image coords, then invert back
    cv::Point2f rot_center = (rot_tl + rot_br) * 0.5f;
    cv::Point2f orig_center(
        static_cast<float>(inv_rot.at<double>(0, 0) * rot_center.x +
                           inv_rot.at<double>(0, 1) * rot_center.y +
                           inv_rot.at<double>(0, 2)),
        static_cast<float>(inv_rot.at<double>(1, 0) * rot_center.x +
                           inv_rot.at<double>(1, 1) * rot_center.y +
                           inv_rot.at<double>(1, 2)));
    orig_center += bias1;

    const double cos_a = std::cos(angle_deg * kPi / 180.0);
    const double sin_a = std::sin(angle_deg * kPi / 180.0);

    out_pts.clear();
    out_world.clear();
    float bx1 = 1e9f, by1 = 1e9f, bx2 = -1e9f, by2 = -1e9f;

    for (int i = 0; i < 21; ++i) {
        const float lx = (lm_mat.at<float>(i, 0) - 112.0f) * scale_fac;
        const float ly = (lm_mat.at<float>(i, 1) - 112.0f) * scale_fac;
        const float lz = lm_mat.at<float>(i, 2) * scale_fac;

        // OpenCV getRotationMatrix2D((0,0), angle) upper-left: [cos, sin; -sin, cos]
        const float rx = static_cast<float>(lx * cos_a - ly * sin_a) + orig_center.x;
        const float ry = static_cast<float>(lx * sin_a + ly * cos_a) + orig_center.y;
        out_pts.emplace_back(rx, ry);
        out_world.emplace_back(rx, ry, lz);
        bx1 = std::min(bx1, rx);
        by1 = std::min(by1, ry);
        bx2 = std::max(bx2, rx);
        by2 = std::max(by2, ry);
    }

    out_bbox = cv::Rect(static_cast<int>(bx1), static_cast<int>(by1),
                        static_cast<int>(bx2 - bx1), static_cast<int>(by2 - by1)) &
               cv::Rect(0, 0, frame_bgr.cols, frame_bgr.rows);
    return true;
}

HandGestureType GestureEngine::classify_landmarks(const std::vector<cv::Point2f>& pts) const {
    if (pts.size() < 21) return HandGestureType::None;
    const cv::Point2f& wrist = pts[0];

    auto finger_up = [&](int mcp, int pip, int tip) -> bool {
        return dist2d(wrist, pts[static_cast<size_t>(tip)]) >
               dist2d(wrist, pts[static_cast<size_t>(pip)]) * 1.12f &&
               dist2d(wrist, pts[static_cast<size_t>(pip)]) >
               dist2d(wrist, pts[static_cast<size_t>(mcp)]) * 0.95f;
    };

    const bool thumb = dist2d(pts[17], pts[4]) > dist2d(pts[17], pts[3]) * 1.12f;
    const bool index = finger_up(5, 6, 8);
    const bool middle = finger_up(9, 10, 12);
    const bool ring = finger_up(13, 14, 16);
    const bool pinky = finger_up(17, 18, 20);

    const int four_count = static_cast<int>(index) + static_cast<int>(middle) +
                           static_cast<int>(ring) + static_cast<int>(pinky);

    if (four_count >= 4 && thumb && dist2d(wrist, pts[9]) > 35.0f) {
        return HandGestureType::OpenPalm;
    }
    if (index && middle && !ring && !pinky) {
        return HandGestureType::Victory;
    }
    if (thumb && four_count == 0 && pts[4].y < pts[2].y - 10.0f) {
        return HandGestureType::ThumbsUp;
    }
    if (!thumb && four_count == 0) {
        return HandGestureType::Fist;
    }
    if (index && !middle && !ring && !pinky) {
        const float dx = pts[8].x - pts[5].x;
        if (dx > 22.0f) return HandGestureType::PointRight;
        if (dx < -22.0f) return HandGestureType::PointLeft;
    }
    return HandGestureType::None;
}

GestureResult GestureEngine::analyze(const cv::Mat& frame_bgr) {
    GestureResult res;
    if (!ready_ || frame_bgr.empty()) return res;

    auto palms = detect_palms(frame_bgr);
    if (palms.empty()) {
        hold_candidate_ = HandGestureType::None;
        hold_count_ = 0;
        return res;
    }

    std::vector<cv::Point3f> world_pts;
    if (!estimate_handpose(frame_bgr, palms[0], res.landmarks_2d, world_pts, res.hand_bbox, res.confidence)) {
        return res;
    }

    res.hand_detected = true;
    res.raw_gesture = classify_landmarks(res.landmarks_2d);
    res.label = gesture_to_string(res.raw_gesture);

    if (res.raw_gesture != HandGestureType::None) {
        if (res.raw_gesture == hold_candidate_) {
            ++hold_count_;
        } else {
            hold_candidate_ = res.raw_gesture;
            hold_count_ = 1;
        }
        const auto now = std::chrono::steady_clock::now();
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_trigger_).count();
        if (hold_count_ >= cfg_.gesture_hold_frames && elapsed >= cfg_.gesture_cooldown_ms) {
            res.triggered_gesture = res.raw_gesture;
            last_trigger_ = now;
            hold_count_ = 0;
        }
    } else {
        hold_candidate_ = HandGestureType::None;
        hold_count_ = 0;
    }
    return res;
}

}  // namespace ninja_robot
