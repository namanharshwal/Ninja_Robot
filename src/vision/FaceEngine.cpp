#include "ninja_robot/vision/FaceEngine.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace ninja_robot {

FaceEngine::FaceEngine(const RobotConfig& cfg) : cfg_(cfg) {}

bool FaceEngine::init() {
    try {
        if (!fs::exists(cfg_.yunet_model)) {
            std::cerr << "[FaceEngine] Missing YuNet model: " << cfg_.yunet_model << "\n";
            return false;
        }
        detector_ = cv::FaceDetectorYN::create(
            cfg_.yunet_model, "",
            cv::Size(cfg_.camera_width, cfg_.camera_height),
            cfg_.face_score_threshold, 0.3f, 100);
        last_input_size_ = cv::Size(cfg_.camera_width, cfg_.camera_height);

        if (fs::exists(cfg_.sface_model)) {
            recognizer_ = cv::FaceRecognizerSF::create(cfg_.sface_model, "");
        } else {
            std::cerr << "[FaceEngine] Warning: SFace model missing (" << cfg_.sface_model
                      << "); recognition disabled\n";
        }

        load_database();
        ready_ = (detector_ != nullptr);
        std::cout << "[FaceEngine] Initialized YuNet"
                  << (recognizer_ ? " + SFace" : "")
                  << " (enrolled faces: " << db_.size() << ")\n";
        return ready_;
    } catch (const cv::Exception& ex) {
        std::cerr << "[FaceEngine] OpenCV init error: " << ex.what() << "\n";
        return false;
    }
}

FaceAnalysisResult FaceEngine::analyze(const cv::Mat& frame_bgr, bool run_recognition) {
    FaceAnalysisResult res;
    if (!ready_ || frame_bgr.empty() || !detector_) return res;
    std::lock_guard<std::mutex> eng_lock(engine_mu_);

    // Run YuNet at half resolution (320x240) for ~3x faster Pi 4 CPU tracking (~25-30 FPS)
    cv::Mat det_input;
    float scale_x = 1.0f;
    float scale_y = 1.0f;
    if (frame_bgr.cols >= 480) {
        cv::resize(frame_bgr, det_input, cv::Size(320, 240), 0, 0, cv::INTER_LINEAR);
        scale_x = static_cast<float>(frame_bgr.cols) / 320.0f;
        scale_y = static_cast<float>(frame_bgr.rows) / 240.0f;
    } else {
        det_input = frame_bgr;
    }

    if (det_input.size() != last_input_size_) {
        detector_->setInputSize(det_input.size());
        last_input_size_ = det_input.size();
    }

    const auto now = std::chrono::steady_clock::now();
    cv::Mat faces_mat;
    detector_->detect(det_input, faces_mat);
    if (faces_mat.empty() || faces_mat.rows == 0) {
        prev_has_human_ = false;
        if (!cached_name_.empty() &&
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_face_seen_at_).count() > 1500) {
            cached_name_.clear();
            cached_sim_ = 0.0f;
        }
        return res;
    }
    last_face_seen_at_ = now;
    const bool new_arrival = !prev_has_human_;
    prev_has_human_ = true;

    // Scale coordinates back to full frame resolution for accurate SFace recognition & overlay
    cv::Mat faces_full = faces_mat.clone();
    for (int i = 0; i < faces_full.rows; ++i) {
        faces_full.at<float>(i, 0) *= scale_x;
        faces_full.at<float>(i, 1) *= scale_y;
        faces_full.at<float>(i, 2) *= scale_x;
        faces_full.at<float>(i, 3) *= scale_y;
        for (int k = 0; k < 5; ++k) {
            faces_full.at<float>(i, 4 + 2 * k) *= scale_x;
            faces_full.at<float>(i, 5 + 2 * k) *= scale_y;
        }
    }

    res.has_human = true;
    int best_area = -1;

    for (int i = 0; i < faces_full.rows; ++i) {
        FaceMatch fm;
        int x = static_cast<int>(faces_full.at<float>(i, 0));
        int y = static_cast<int>(faces_full.at<float>(i, 1));
        int w = static_cast<int>(faces_full.at<float>(i, 2));
        int h = static_cast<int>(faces_full.at<float>(i, 3));
        fm.bbox = cv::Rect(x, y, w, h) & cv::Rect(0, 0, frame_bgr.cols, frame_bgr.rows);
        fm.det_score = faces_full.at<float>(i, 14);
        for (int k = 0; k < 5; ++k) {
            fm.keypoints.emplace_back(faces_full.at<float>(i, 4 + 2 * k),
                                      faces_full.at<float>(i, 5 + 2 * k));
        }

        if (fm.bbox.area() > best_area) {
            best_area = fm.bbox.area();
            res.primary_index = i;
        }
        res.faces.push_back(std::move(fm));
    }

    if (res.primary_index >= 0) {
        auto& primary = res.faces[static_cast<size_t>(res.primary_index)];
        const double cx = primary.bbox.x + primary.bbox.width * 0.5;
        const double cy = primary.bbox.y + primary.bbox.height * 0.5;
        res.norm_err_x = (cx - frame_bgr.cols * 0.5) / (frame_bgr.cols * 0.5);
        res.norm_err_y = (cy - frame_bgr.rows * 0.5) / (frame_bgr.rows * 0.5);

        bool has_db = false;
        {
            std::lock_guard<std::mutex> lock(db_mu_);
            has_db = !db_.empty();
        }
        const bool need_rec = has_db && recognizer_ &&
                              (run_recognition || new_arrival || cached_name_.empty());
        if (need_rec) {
            cv::Mat aligned;
            recognizer_->alignCrop(frame_bgr, faces_full.row(res.primary_index), aligned);
            cv::Mat feat;
            recognizer_->feature(aligned, feat);
            auto [matched_name, sim] = match_embedding(feat);
            if (!matched_name.empty()) {
                primary.name = matched_name;
                primary.similarity = sim;
                res.recognized_name = matched_name;
                cached_name_ = matched_name;
                cached_sim_ = sim;
                cached_bbox_ = primary.bbox;
                cached_at_ = now;
            } else if (run_recognition) {
                cached_name_.clear();
                cached_sim_ = 0.0f;
            }
        } else if (!cached_name_.empty() &&
                   std::chrono::duration_cast<std::chrono::milliseconds>(now - cached_at_).count() <= 2000) {
            const int dx = (primary.bbox.x + primary.bbox.width / 2) - (cached_bbox_.x + cached_bbox_.width / 2);
            const int dy = (primary.bbox.y + primary.bbox.height / 2) - (cached_bbox_.y + cached_bbox_.height / 2);
            if (dx * dx + dy * dy <= 140 * 140) {
                primary.name = cached_name_;
                primary.similarity = cached_sim_;
                res.recognized_name = cached_name_;
                cached_bbox_ = primary.bbox;
            }
        }
    }

    return res;
}

bool FaceEngine::enroll_face(const std::string& name, const cv::Mat& frame_bgr, std::string& out_error) {
    if (!ready_ || !detector_ || !recognizer_) {
        out_error = "Face recognition engine not initialized";
        return false;
    }
    std::string clean_name = name;
    while (!clean_name.empty() && std::isspace(static_cast<unsigned char>(clean_name.front()))) {
        clean_name.erase(clean_name.begin());
    }
    while (!clean_name.empty() && std::isspace(static_cast<unsigned char>(clean_name.back()))) {
        clean_name.pop_back();
    }
    if (clean_name.empty()) {
        out_error = "Name cannot be empty";
        return false;
    }
    if (frame_bgr.empty()) {
        out_error = "No camera frame available";
        return false;
    }

    cv::Mat aligned;
    cv::Mat feat_flat;
    {
        std::lock_guard<std::mutex> eng_lock(engine_mu_);
        if (frame_bgr.size() != last_input_size_) {
            detector_->setInputSize(frame_bgr.size());
            last_input_size_ = frame_bgr.size();
        }

        cv::Mat faces_mat;
        detector_->detect(frame_bgr, faces_mat);
        if (faces_mat.empty() || faces_mat.rows == 0) {
            out_error = "No face detected in frame; look directly at the camera";
            return false;
        }

        int best_row = 0;
        float best_area = 0.0f;
        for (int i = 0; i < faces_mat.rows; ++i) {
            float area = faces_mat.at<float>(i, 2) * faces_mat.at<float>(i, 3);
            if (area > best_area) {
                best_area = area;
                best_row = i;
            }
        }

        recognizer_->alignCrop(frame_bgr, faces_mat.row(best_row), aligned);
        cv::Mat feat;
        recognizer_->feature(aligned, feat);
        feat_flat = feat.reshape(1, 1).clone();
        cached_name_ = clean_name;
        cached_sim_ = 1.0f;
        cached_bbox_ = cv::Rect(
            static_cast<int>(faces_mat.at<float>(best_row, 0)),
            static_cast<int>(faces_mat.at<float>(best_row, 1)),
            static_cast<int>(faces_mat.at<float>(best_row, 2)),
            static_cast<int>(faces_mat.at<float>(best_row, 3)));
        cached_at_ = std::chrono::steady_clock::now();
        last_face_seen_at_ = cached_at_;
    }

    EnrolledFace entry;
    entry.name = clean_name;
    entry.embedding.assign(feat_flat.ptr<float>(), feat_flat.ptr<float>() + feat_flat.cols);

    size_t total_faces = 0;
    {
        std::lock_guard<std::mutex> lock(db_mu_);
        auto to_low = [](std::string s) {
            std::transform(s.begin(), s.end(), s.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        };
        const std::string target_low = to_low(clean_name);
        bool updated = false;
        for (auto& existing : db_) {
            if (to_low(existing.name) == target_low) {
                existing.name = clean_name;
                existing.embedding = entry.embedding;
                updated = true;
                break;
            }
        }
        if (!updated) {
            db_.push_back(std::move(entry));
        }
        if (!save_database()) {
            out_error = "Failed writing faces database";
            return false;
        }
        total_faces = db_.size();
    }

    // Save lightweight 112x112 aligned preview thumbnail
    fs::path dir = fs::path(cfg_.faces_db_path).parent_path();
    fs::create_directories(dir);
    cv::imwrite((dir / (clean_name + ".jpg")).string(), aligned);
    std::cout << "[FaceEngine] Saved lightweight SFace identity for '" << clean_name << "' ("
              << total_faces << " total)\n";
    return true;
}

bool FaceEngine::delete_face(const std::string& name) {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto old_sz = db_.size();
    db_.erase(std::remove_if(db_.begin(), db_.end(),
                             [&](const EnrolledFace& e) { return e.name == name; }),
              db_.end());
    if (db_.size() != old_sz) {
        save_database();
        return true;
    }
    return false;
}

std::vector<std::string> FaceEngine::list_enrolled_names() const {
    std::lock_guard<std::mutex> lock(db_mu_);
    std::vector<std::string> names;
    for (const auto& e : db_) {
        if (std::find(names.begin(), names.end(), e.name) == names.end()) {
            names.push_back(e.name);
        }
    }
    return names;
}

std::pair<std::string, float> FaceEngine::match_embedding(const cv::Mat& feat) const {
    std::lock_guard<std::mutex> lock(db_mu_);
    if (db_.empty() || !recognizer_) return {"", 0.0f};

    std::string best_name;
    double best_score = -1.0;

    for (const auto& e : db_) {
        cv::Mat db_feat(1, static_cast<int>(e.embedding.size()), CV_32F,
                        const_cast<float*>(e.embedding.data()));
        const double score = recognizer_->match(feat, db_feat, cv::FaceRecognizerSF::DisType::FR_COSINE);
        if (score > best_score) {
            best_score = score;
            best_name = e.name;
        }
    }

    if (best_score >= cfg_.sface_cosine_threshold) {
        return {best_name, static_cast<float>(best_score)};
    }
    return {"", static_cast<float>(best_score)};
}

bool FaceEngine::load_database() {
    std::lock_guard<std::mutex> lock(db_mu_);
    db_.clear();
    if (!fs::exists(cfg_.faces_db_path)) return true;

    try {
        std::ifstream in(cfg_.faces_db_path);
        nlohmann::json j;
        in >> j;
        if (j.contains("faces") && j["faces"].is_array()) {
            for (const auto& item : j["faces"]) {
                EnrolledFace ef;
                ef.name = item.value("name", "");
                ef.embedding = item.value("embedding", std::vector<float>{});
                if (!ef.name.empty() && !ef.embedding.empty()) {
                    db_.push_back(std::move(ef));
                }
            }
        }
        return true;
    } catch (const std::exception& ex) {
        std::cerr << "[FaceEngine] Failed loading DB: " << ex.what() << "\n";
        return false;
    }
}

bool FaceEngine::save_database() const {
    try {
        fs::create_directories(fs::path(cfg_.faces_db_path).parent_path());
        nlohmann::json j;
        j["faces"] = nlohmann::json::array();
        for (const auto& ef : db_) {
            j["faces"].push_back({{"name", ef.name}, {"embedding", ef.embedding}});
        }
        std::ofstream out(cfg_.faces_db_path);
        out << j.dump(2);
        return true;
    } catch (const std::exception& ex) {
        std::cerr << "[FaceEngine] Failed saving DB: " << ex.what() << "\n";
        return false;
    }
}

}  // namespace ninja_robot
