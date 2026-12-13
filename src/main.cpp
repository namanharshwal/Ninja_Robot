#include <QApplication>
#include <QGuiApplication>
#include <QMetaObject>
#include <QScreen>
#include <QTimer>

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>

#include "ninja_robot/ai/ConversationManager.hpp"
#include "ninja_robot/ai/TogetherClient.hpp"
#include "ninja_robot/audio/AudioCapture.hpp"
#include "ninja_robot/audio/AudioPlayer.hpp"
#include "ninja_robot/audio/EdgeTTSClient.hpp"
#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/ArmGestureController.hpp"
#include "ninja_robot/hardware/AutonomousController.hpp"
#include "ninja_robot/hardware/BluetoothHC05.hpp"
#include "ninja_robot/hardware/MotorDriverL298N.hpp"
#include "ninja_robot/hardware/NeckController.hpp"
#include "ninja_robot/hardware/PCA9685.hpp"
#include "ninja_robot/hardware/UltrasonicHCSR04.hpp"
#include "ninja_robot/net/ControlServer.hpp"
#include "ninja_robot/ui/ChestDashboard.hpp"
#include "ninja_robot/ui/FaceWindow.hpp"
#include "ninja_robot/vision/CameraManager.hpp"
#include "ninja_robot/vision/FaceEngine.hpp"
#include "ninja_robot/vision/GestureEngine.hpp"

using namespace ninja_robot;

namespace {
std::atomic<bool> g_quit_requested{false};
void handle_sig(int) {
    g_quit_requested.store(true);
}
}  // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, handle_sig);
    std::signal(SIGTERM, handle_sig);

    bool headless = false;
    std::string root_dir = ".";
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--headless") headless = true;
        else if (arg == "--root" && i + 1 < argc) root_dir = argv[++i];
    }

    RobotConfig cfg = load_config(root_dir);
    cv::setNumThreads(2);
    std::cout << "=== Ninja Robot (" << cfg.robot_name << ") Starting ===\n";
    std::cout << "TTS Voices: HI=" << cfg.tts_voice << " EN=" << cfg.tts_voice_en
              << " | LLM: " << cfg.together_chat_model << "\n";

    PCA9685 pca(cfg.i2c_device, cfg.i2c_address, cfg.pwm_freq_hz, cfg.servo_min_us, cfg.servo_max_us);
    pca.init();

    NeckController neck(pca, cfg);
    neck.center();
    neck.start();

    ArmGestureController arms(pca, cfg);
    arms.start();

    UltrasonicHCSR04 ultrasonic(cfg);
    ultrasonic.start();

    MotorDriverL298N base(cfg, ultrasonic);
    base.start();

    AutonomousController autonomy(cfg, base, neck, ultrasonic);
    autonomy.start();

    CameraManager camera(cfg);
    camera.start();

    FaceEngine face_engine(cfg);
    face_engine.init();

    GestureEngine gesture_engine(cfg);
    gesture_engine.init();

    AudioCapture mic(cfg);
    AudioPlayer speaker(cfg);
    EdgeTTSClient tts(cfg);
    TogetherClient together(cfg);
    ConversationManager convo(cfg, mic, speaker, tts, together, arms, base, neck);

    auto enroll_face_cb = [&](const std::string& name) -> std::pair<bool, std::string> {
        std::string last_err = "Camera frame not available yet";
        for (int attempt = 0; attempt < 4; ++attempt) {
            cv::Mat frame;
            uint64_t seq = 0;
            if (camera.get_latest_frame(frame, seq)) {
                if (face_engine.enroll_face(name, frame, last_err)) {
                    return {true, "Enrolled lightweight identity for " + name};
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }
        return {false, last_err};
    };

    convo.set_enroll_face_callback(enroll_face_cb);

    mic.set_utterance_callback([&](std::vector<uint8_t> wav) {
        convo.submit_utterance_wav(std::move(wav));
    });
    mic.start();
    convo.start();

    AutonomousController* autonomy_ptr = &autonomy;
    convo.set_autonomous_wakeup(autonomy.is_autonomous());

    auto dispatch_remote_cmd = [&](const RemoteCommand& cmd) {
        if (cmd.type == "joystick") {
            autonomy_ptr->notify_manual_override(false);
            base.drive_360(cmd.a, cmd.b);
        } else if (cmd.type == "stop") {
            autonomy_ptr->set_patrol(false);
            base.emergency_stop();
            convo.stop_speaking();
        } else if (cmd.type == "autonomous") {
            const bool en = (cmd.a > 0.5);
            autonomy_ptr->set_autonomous(en);
            convo.set_autonomous_wakeup(en);
        } else if (cmd.type == "patrol") {
            const bool en = (cmd.a > 0.5);
            autonomy_ptr->set_patrol(en);
            if (en) convo.set_autonomous_wakeup(true);
        } else if (cmd.type == "gesture") {
            arms.trigger_gesture_by_name(cmd.text);
        } else if (cmd.type == "neck") {
            neck.set_auto_track(false);
            neck.set_angles(cmd.a, cmd.b);
        } else if (cmd.type == "track") {
            neck.set_auto_track(cmd.a > 0.5);
        } else if (cmd.type == "invert_tilt") {
            neck.set_tilt_invert(cmd.a > 0.5);
        } else if (cmd.type == "test_neck") {
            neck.start_demo_sweep();
        } else if (cmd.type == "move") {
            autonomy_ptr->notify_manual_override(false);
            if (cmd.text == "forward") base.command_move_forward();
            else if (cmd.text == "backward") base.command_move_backward();
            else if (cmd.text == "left") base.command_turn_left_90();
            else if (cmd.text == "right") base.command_turn_right_90();
            else base.emergency_stop();
        } else if (cmd.type == "speak") {
            convo.speak_text_async(cmd.text, false);
        } else if (cmd.type == "prompt") {
            convo.submit_text_prompt(cmd.text);
        } else if (cmd.type == "wake") {
            convo.force_wake(cmd.a > 0.5);
        }
    };

    convo.set_action_callback([&](const std::string& type, double a, double b, const std::string& text) {
        RemoteCommand c;
        c.type = type;
        c.a = a;
        c.b = b;
        c.text = text;
        dispatch_remote_cmd(c);
    });
    convo.set_situation_provider([&]() {
        const auto faces = face_engine.list_enrolled_names();
        std::string fstr;
        for (size_t i = 0; i < faces.size(); ++i) {
            if (i > 0) fstr += ", ";
            fstr += faces[i];
        }
        return std::string("Mode=") + (autonomy.is_autonomous() ? "AUTONOMOUS" : "MANUAL") +
               ", Patrol=" + (autonomy.is_patrol() ? "ON" : "OFF") +
               " (" + autonomy.phase() + ")" +
               ", AutoTrack=" + (neck.is_auto_track() ? "ON" : "OFF") +
               ", FrontObstacleCm=" + std::to_string(static_cast<int>(ultrasonic.distance_cm())) +
               (ultrasonic.obstacle_detected() ? " (BLOCKED)" : " (Clear)") +
               ", EnrolledFaces=[" + (fstr.empty() ? "none" : fstr) + "]";
    });

    BluetoothHC05 bt(cfg);
    bt.set_command_callback(dispatch_remote_cmd);
    bt.start();

    ControlServer server(cfg);
    server.set_command_callback(dispatch_remote_cmd);
    server.set_enroll_callback(enroll_face_cb);
    server.set_delete_face_callback([&](const std::string& name) {
        return face_engine.delete_face(name);
    });
    server.start();

    ultrasonic.set_obstacle_callback([&](double cm) {
        std::cout << "[Safety] Obstacle at " << cm << " cm -> stopping forward motion\n";
    });

    // Shared latest UI data protected by mutex
    std::mutex ui_mu;
    cv::Mat ui_annotated;
    TelemetrySnapshot ui_snap;
    ui_snap.robot_name = cfg.robot_name;
    ui_snap.state = robot_state_to_string(convo.state());
    ui_snap.auto_track = neck.is_auto_track();
    ui_snap.autonomous_mode = autonomy.is_autonomous();
    ui_snap.patrol_active = autonomy.is_patrol();
    ui_snap.autonomous_phase = autonomy.phase();
    ui_snap.pca_hw = pca.is_hardware_active();
    ui_snap.motor_driver = (cfg.motor_driver_type == "l298n") ? "L298N" : "ZK-5AD";
    ui_snap.l298n_hw = base.is_hardware_active();
    ui_snap.hcsr04_hw = ultrasonic.is_hardware_active();
    ui_snap.hc05_hw = bt.is_connected();
    ui_snap.camera_open = camera.is_camera_open();
    ui_snap.enrolled_faces = face_engine.list_enrolled_names();
    server.update_telemetry(ui_snap);
    double gaze_x = 0.0, gaze_y = 0.0;
    bool gaze_vis = false;

    // Async Hand Gesture worker thread (prevents stalling face tracking loop)
    std::atomic<bool> vision_running{true};
    std::mutex gest_mu;
    GestureResult shared_gest_res;
    std::string shared_gest_label = "none";
    std::thread gesture_thread([&]() {
        uint64_t gest_last_seq = 0;
        while (vision_running.load() && !g_quit_requested.load()) {
            try {
                cv::Mat frame;
                uint64_t seq = 0;
                if (gesture_engine.is_ready() && camera.get_latest_frame(frame, seq) && seq != gest_last_seq) {
                    gest_last_seq = seq;
                    GestureResult res = gesture_engine.analyze(frame);
                    {
                        std::lock_guard<std::mutex> lock(gest_mu);
                        shared_gest_res = res;
                        shared_gest_label = res.hand_detected ? res.label : "none";
                    }
                    if (res.triggered_gesture != HandGestureType::None) {
                        std::cout << "[Gesture] Triggered: " << res.label << "\n";
                        convo.on_hand_gesture(res.label);
                    }
                }
            } catch (const std::exception& ex) {
                std::cerr << "[Gesture] Loop exception: " << ex.what() << "\n";
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(240));
        }
    });

    // Vision + Telemetry worker thread
    std::thread vision_thread([&]() {
        uint64_t last_seq = 0;
        int frame_idx = 0;
        double measured_track_fps = 0.0;
        auto track_t0 = std::chrono::steady_clock::now();
        int track_cnt = 0;
        auto last_bt_tel = std::chrono::steady_clock::now();
        auto last_idle_tel = std::chrono::steady_clock::now() - std::chrono::seconds(1);

        auto build_snapshot = [&]() {
            TelemetrySnapshot snap;
            snap.robot_name = cfg.robot_name;
            snap.state = robot_state_to_string(convo.state());
            snap.active_user = convo.active_user();
            {
                std::lock_guard<std::mutex> lock(gest_mu);
                snap.hand_gesture = shared_gest_label;
            }
            snap.pan_deg = neck.pan_deg();
            snap.tilt_deg = neck.tilt_deg();
            snap.auto_track = neck.is_auto_track();
            snap.autonomous_mode = autonomy.is_autonomous();
            snap.patrol_active = autonomy.is_patrol();
            snap.autonomous_phase = autonomy.phase();
            {
                const auto tr = convo.recent_transcript();
                const size_t start_i = (tr.size() > 12) ? (tr.size() - 12) : 0;
                for (size_t i = start_i; i < tr.size(); ++i) {
                    snap.transcript.push_back({tr[i].speaker, tr[i].text});
                }
            }
            snap.distance_cm = ultrasonic.distance_cm();
            snap.obstacle = ultrasonic.obstacle_detected();
            snap.left_speed = base.left_speed();
            snap.right_speed = base.right_speed();
            snap.motion_state = base.motion_state();
            snap.pca_hw = pca.is_hardware_active();
            snap.motor_driver = (cfg.motor_driver_type == "l298n") ? "L298N" : "ZK-5AD";
            snap.l298n_hw = base.is_hardware_active();
            snap.hcsr04_hw = ultrasonic.is_hardware_active();
            snap.hc05_hw = bt.is_connected();
            snap.camera_open = camera.is_camera_open();
            snap.camera_fps = camera.measured_fps();
            snap.tracking_fps = measured_track_fps;
            snap.enrolled_faces = face_engine.list_enrolled_names();
            return snap;
        };

        while (vision_running.load() && !g_quit_requested.load()) {
            try {
            cv::Mat frame;
            uint64_t seq = 0;
            if (!camera.wait_for_frame(frame, last_seq, seq, 45)) {
                if (!camera.is_camera_open()) {
                    neck.update_tracking(0.0, 0.0, false);
                }
                const auto now_idle = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::milliseconds>(now_idle - last_idle_tel).count() >= 150) {
                    last_idle_tel = now_idle;
                    TelemetrySnapshot snap = build_snapshot();
                    server.update_telemetry(snap);
                    std::lock_guard<std::mutex> lock(ui_mu);
                    ui_snap = snap;
                }
                continue;
            }
            last_seq = seq;
            ++frame_idx;
            ++track_cnt;
            const auto now_track = std::chrono::steady_clock::now();
            const double track_sec = std::chrono::duration<double>(now_track - track_t0).count();
            if (track_sec >= 2.0) {
                measured_track_fps = static_cast<double>(track_cnt) / track_sec;
                track_cnt = 0;
                track_t0 = now_track;
            }

            // Run SFace every 8 frames (~260ms) when already tracking, plus instant frame-0 recognition
            const bool run_rec = (frame_idx % 8 == 0);
            FaceAnalysisResult face_res = face_engine.analyze(frame, run_rec);

            neck.update_tracking(face_res.norm_err_x, face_res.norm_err_y, face_res.has_human);
            convo.on_face_observation(face_res.has_human, face_res.recognized_name);
            autonomy.update_context(face_res.has_human, convo.state());

            GestureResult gest_res;
            {
                std::lock_guard<std::mutex> lock(gest_mu);
                gest_res = shared_gest_res;
            }

            // Annotate preview frame
            cv::Mat vis = frame.clone();
            for (size_t i = 0; i < face_res.faces.size(); ++i) {
                const auto& f = face_res.faces[i];
                const bool primary = (static_cast<int>(i) == face_res.primary_index);
                cv::Scalar col = !f.name.empty() ? cv::Scalar(0, 235, 130)
                                                 : (primary ? cv::Scalar(0, 212, 255) : cv::Scalar(160, 160, 160));
                cv::rectangle(vis, f.bbox, col, 2);
                std::string lbl = f.name.empty() ? "Human" : f.name;
                cv::putText(vis, lbl, cv::Point(f.bbox.x, std::max(18, f.bbox.y - 6)),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, col, 2);
            }
            if (gest_res.hand_detected) {
                cv::rectangle(vis, gest_res.hand_bbox, cv::Scalar(255, 180, 0), 2);
                cv::putText(vis, "Hand: " + gest_res.label,
                            cv::Point(gest_res.hand_bbox.x, std::max(18, gest_res.hand_bbox.y - 6)),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 180, 0), 2);
            }
            // Crosshair at frame center
            cv::drawMarker(vis, cv::Point(vis.cols / 2, vis.rows / 2), cv::Scalar(90, 90, 90), cv::MARKER_CROSS, 16, 1);

            TelemetrySnapshot snap = build_snapshot();

            server.update_telemetry(snap);
            if (frame_idx % 6 == 0) {
                cv::Mat preview_small;
                cv::resize(vis, preview_small, cv::Size(480, 360), 0, 0, cv::INTER_NEAREST);
                server.update_preview_frame(preview_small);
            }

            {
                std::lock_guard<std::mutex> lock(ui_mu);
                ui_annotated = std::move(vis);
                ui_snap = snap;
                gaze_x = face_res.norm_err_x;
                gaze_y = face_res.norm_err_y;
                gaze_vis = face_res.has_human;
            }

            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_bt_tel).count() >= 500) {
                last_bt_tel = now;
                bt.send_telemetry("AU:" + std::string(snap.autonomous_mode ? "1" : "0") +
                                  ",PA:" + std::string(snap.patrol_active ? "1" : "0") +
                                  ",D:" + std::to_string(static_cast<int>(snap.distance_cm)) +
                                  ",ST:" + snap.state + ",U:" + snap.active_user);
            }
            } catch (const std::exception& ex) {
                std::cerr << "[Vision] Loop exception: " << ex.what() << "\n";
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        }
    });

    int exit_code = 0;
    if (headless) {
        std::cout << "[Main] Running in headless mode. Press Ctrl+C to exit.\n";
        while (!g_quit_requested.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    } else {
        QApplication app(argc, argv);

        FaceWindow face_win;
        ChestDashboard chest_win(cfg);

        convo.set_amplitude_callback([&](double rms) {
            QMetaObject::invokeMethod(&face_win, [&face_win, rms]() {
                face_win.set_mouth_amplitude(rms);
            }, Qt::QueuedConnection);
        });
        convo.set_state_callback([&](RobotState st, const std::string& user) {
            QMetaObject::invokeMethod(&face_win, [&face_win, st, user]() {
                face_win.set_robot_state(st, user);
            }, Qt::QueuedConnection);
        });

        chest_win.set_command_callback(dispatch_remote_cmd);
        chest_win.set_prompt_callback([&](const std::string& txt) {
            convo.submit_text_prompt(txt);
        });
        chest_win.set_enroll_callback([&](const std::string& name) -> std::pair<bool, std::string> {
            cv::Mat frame;
            uint64_t seq = 0;
            if (!camera.get_latest_frame(frame, seq)) return {false, "Camera frame unavailable"};
            std::string err;
            bool ok = face_engine.enroll_face(name, frame, err);
            return {ok, ok ? ("Enrolled " + name) : err};
        });
        chest_win.set_delete_face_callback([&](const std::string& name) {
            return face_engine.delete_face(name);
        });

        // Auto Dual-Monitor or Single-Monitor Dev Placement
        const auto screens = QGuiApplication::screens();
        if (cfg.auto_dual_display && screens.size() >= 2) {
            // Smaller screen -> Face display; Larger screen -> Chest dashboard
            QScreen* face_scr = screens[0];
            QScreen* chest_scr = screens[1];
            if (screens[1]->geometry().width() < screens[0]->geometry().width()) {
                face_scr = screens[1];
                chest_scr = screens[0];
            }
            face_win.setGeometry(face_scr->geometry());
            face_win.showFullScreen();
            chest_win.setGeometry(chest_scr->geometry());
            chest_win.showMaximized();
        } else {
            chest_win.resize(960, 560);
            chest_win.show();
            face_win.resize(480, 288);
        }

        chest_win.set_face_toggle_callback([&]() {
            if (face_win.isVisible()) face_win.hide();
            else {
                face_win.show();
                face_win.raise();
            }
        });

        QTimer ui_timer;
        QObject::connect(&ui_timer, &QTimer::timeout, [&]() {
            if (g_quit_requested.load()) {
                app.quit();
                return;
            }
            cv::Mat frame;
            TelemetrySnapshot snap;
            double gx = 0.0, gy = 0.0;
            bool gv = false;
            {
                std::lock_guard<std::mutex> lock(ui_mu);
                if (!ui_annotated.empty()) frame = ui_annotated.clone();
                snap = ui_snap;
                gx = gaze_x;
                gy = gaze_y;
                gv = gaze_vis;
            }
            face_win.set_gaze(gx, gy, gv);
            face_win.set_obstacle_alert(snap.obstacle);
            chest_win.update_frame_and_telemetry(frame, snap, convo.recent_transcript());
        });
        ui_timer.start(40);

        exit_code = app.exec();
        g_quit_requested.store(true);
    }

    vision_running.store(false);
    if (gesture_thread.joinable()) gesture_thread.join();
    if (vision_thread.joinable()) vision_thread.join();

    server.stop();
    bt.stop();
    convo.stop();
    mic.stop();
    camera.stop();
    autonomy.stop();
    base.stop();
    ultrasonic.stop();
    arms.stop();
    neck.stop();
    neck.center();
    pca.disable_all();

    return exit_code;
}
