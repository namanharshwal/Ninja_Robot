#include "ninja_robot/net/ControlServer.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <netinet/in.h>
#include <nlohmann/json.hpp>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>

namespace ninja_robot {
namespace {

void send_http_response(int fd, int status, const std::string& content_type, const std::string& body) {
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status << (status == 200 ? " OK" : " Bad Request") << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Access-Control-Allow-Origin: *\r\n"
        << "Access-Control-Allow-Headers: Content-Type\r\n"
        << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
        << "Content-Length: " << body.size() << "\r\n"
        << "Connection: close\r\n\r\n"
        << body;
    std::string resp = oss.str();
    size_t sent = 0;
    while (sent < resp.size()) {
        ssize_t n = ::send(fd, resp.data() + sent, resp.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += static_cast<size_t>(n);
    }
}

void send_http_bytes(int fd, const std::string& content_type, const std::vector<uint8_t>& data) {
    std::ostringstream oss;
    oss << "HTTP/1.1 200 OK\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Access-Control-Allow-Origin: *\r\n"
        << "Content-Length: " << data.size() << "\r\n"
        << "Connection: close\r\n\r\n";
    std::string hdr = oss.str();
    (void)::send(fd, hdr.data(), hdr.size(), MSG_NOSIGNAL);
    size_t sent = 0;
    while (sent < data.size()) {
        ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += static_cast<size_t>(n);
    }
}

}  // namespace

ControlServer::ControlServer(const RobotConfig& cfg) : cfg_(cfg) {
    snapshot_.robot_name = cfg.robot_name;
}

ControlServer::~ControlServer() {
    stop();
}

bool ControlServer::start() {
    if (running_.load()) return true;

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        std::cerr << "[ControlServer] socket failed\n";
        return false;
    }

    int opt = 1;
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(cfg_.http_port));

    if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "[ControlServer] bind port " << cfg_.http_port << " failed: "
                  << std::strerror(errno) << "\n";
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }
    if (::listen(listen_fd_, 16) < 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        return false;
    }

    running_.store(true);
    accept_thread_ = std::thread(&ControlServer::accept_loop, this);
    std::cout << "[ControlServer] Wi-Fi API listening on http://0.0.0.0:" << cfg_.http_port << "\n";
    return true;
}

void ControlServer::stop() {
    running_.store(false);
    if (listen_fd_ >= 0) {
        ::shutdown(listen_fd_, SHUT_RDWR);
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    if (accept_thread_.joinable()) {
        accept_thread_.join();
    }
}

void ControlServer::update_telemetry(const TelemetrySnapshot& snap) {
    std::lock_guard<std::mutex> lock(data_mu_);
    snapshot_ = snap;
}

void ControlServer::update_preview_frame(const cv::Mat& frame_bgr) {
    if (frame_bgr.empty()) return;
    std::vector<uint8_t> jpg;
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 70};
    if (cv::imencode(".jpg", frame_bgr, jpg, params)) {
        std::lock_guard<std::mutex> lock(data_mu_);
        latest_jpeg_ = std::move(jpg);
    }
}

void ControlServer::accept_loop() {
    while (running_.load()) {
        sockaddr_in cli{};
        socklen_t clen = sizeof(cli);
        int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&cli), &clen);
        if (cfd < 0) {
            if (running_.load()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        std::thread(&ControlServer::handle_client, this, cfd).detach();
    }
}

void ControlServer::handle_client(int client_fd) {
    timeval tv{2, 0};
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    std::string req;
    char buf[4096];
    while (req.size() < 65536) {
        ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
        if (n <= 0) break;
        req.append(buf, static_cast<size_t>(n));
        auto hdr_end = req.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
            size_t content_len = 0;
            auto cl_pos = req.find("Content-Length:");
            if (cl_pos == std::string::npos) cl_pos = req.find("content-length:");
            if (cl_pos != std::string::npos && cl_pos < hdr_end) {
                auto eol = req.find("\r\n", cl_pos);
                try {
                    content_len = std::stoul(req.substr(cl_pos + 15, eol - (cl_pos + 15)));
                } catch (...) {}
            }
            if (req.size() >= hdr_end + 4 + content_len) break;
        }
    }

    auto hdr_end = req.find("\r\n\r\n");
    if (hdr_end == std::string::npos) {
        ::close(client_fd);
        return;
    }

    const std::string header_block = req.substr(0, hdr_end);
    const std::string body = req.substr(hdr_end + 4);
    std::istringstream hss(header_block);
    std::string method, path;
    hss >> method >> path;

    if (method == "OPTIONS") {
        send_http_response(client_fd, 200, "text/plain", "ok");
        ::close(client_fd);
        return;
    }

    if (method == "GET" && path == "/api/status") {
        TelemetrySnapshot s;
        {
            std::lock_guard<std::mutex> lock(data_mu_);
            s = snapshot_;
        }
        nlohmann::json tr = nlohmann::json::array();
        for (const auto& t : s.transcript) {
            tr.push_back({{"speaker", t.speaker}, {"text", t.text}});
        }
        nlohmann::json j = {
            {"robot_name", s.robot_name},
            {"state", s.state},
            {"active_user", s.active_user},
            {"hand_gesture", s.hand_gesture},
            {"pan_deg", s.pan_deg},
            {"tilt_deg", s.tilt_deg},
            {"auto_track", s.auto_track},
            {"autonomous", s.autonomous_mode},
            {"patrol", s.patrol_active},
            {"autonomous_phase", s.autonomous_phase},
            {"distance_cm", s.distance_cm},
            {"obstacle", s.obstacle},
            {"left_speed", s.left_speed},
            {"right_speed", s.right_speed},
            {"motion_state", s.motion_state},
            {"motor_driver", s.motor_driver},
            {"camera_fps", s.camera_fps},
            {"tracking_fps", s.tracking_fps},
            {"hardware", {
                {"pca9685", s.pca_hw},
                {"zk5ad", s.l298n_hw},
                {"l298n", s.l298n_hw},
                {"ultrasonic", s.hcsr04_hw},
                {"hc05", s.hc05_hw},
                {"camera", s.camera_open}
            }},
            {"enrolled_faces", s.enrolled_faces},
            {"transcript", tr}
        };
        send_http_response(client_fd, 200, "application/json", j.dump());
    } else if (method == "GET" && path == "/snapshot.jpg") {
        std::vector<uint8_t> jpg;
        {
            std::lock_guard<std::mutex> lock(data_mu_);
            jpg = latest_jpeg_;
        }
        if (jpg.empty()) {
            send_http_response(client_fd, 404, "text/plain", "No frame yet");
        } else {
            send_http_bytes(client_fd, "image/jpeg", jpg);
        }
    } else if (method == "POST" && path == "/api/command") {
        try {
            auto j = nlohmann::json::parse(body);
            RemoteCommand cmd;
            cmd.type = j.value("type", "");
            cmd.a = j.value("a", 0.0);
            cmd.b = j.value("b", 0.0);
            cmd.text = j.value("text", "");
            if (cmd.type == "joystick") {
                cmd.a = j.value("vx", cmd.a);
                cmd.b = j.value("omega", cmd.b);
            }
            if (on_cmd_) on_cmd_(cmd);
            send_http_response(client_fd, 200, "application/json", "{\"ok\":true}");
        } catch (const std::exception& ex) {
            send_http_response(client_fd, 400, "application/json",
                               nlohmann::json({{"ok", false}, {"error", ex.what()}}).dump());
        }
    } else if (method == "POST" && path == "/api/faces/enroll") {
        try {
            auto j = nlohmann::json::parse(body);
            const std::string name = j.value("name", "");
            if (on_enroll_) {
                auto [ok, msg] = on_enroll_(name);
                send_http_response(client_fd, ok ? 200 : 400, "application/json",
                                   nlohmann::json({{"ok", ok}, {"message", msg}}).dump());
            } else {
                send_http_response(client_fd, 400, "application/json", "{\"ok\":false}");
            }
        } catch (const std::exception& ex) {
            send_http_response(client_fd, 400, "application/json",
                               nlohmann::json({{"ok", false}, {"error", ex.what()}}).dump());
        }
    } else if (method == "POST" && path == "/api/faces/delete") {
        try {
            auto j = nlohmann::json::parse(body);
            const std::string name = j.value("name", "");
            bool ok = on_delete_face_ ? on_delete_face_(name) : false;
            send_http_response(client_fd, 200, "application/json",
                               nlohmann::json({{"ok", ok}}).dump());
        } catch (...) {
            send_http_response(client_fd, 400, "application/json", "{\"ok\":false}");
        }
    } else if (method == "GET" && path == "/manifest.json") {
        const std::string mf_path = resolve_path(cfg_.project_root, "web/manifest.json");
        std::ifstream in(mf_path);
        if (in.is_open()) {
            std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            send_http_response(client_fd, 200, "application/manifest+json", content);
        } else {
            send_http_response(client_fd, 404, "text/plain", "{}");
        }
    } else if (method == "GET" && (path == "/" || path == "/index.html")) {
        const std::string ui_path = resolve_path(cfg_.project_root, "web/index.html");
        std::ifstream in(ui_path);
        if (in.is_open()) {
            std::string html((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            send_http_response(client_fd, 200, "text/html; charset=utf-8", html);
        } else {
            send_http_response(client_fd, 200, "text/plain", "NinjaRobot API Server");
        }
    } else {
        send_http_response(client_fd, 404, "text/plain", "Not Found");
    }

    ::close(client_fd);
}

}  // namespace ninja_robot
