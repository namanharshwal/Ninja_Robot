#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "ninja_robot/ai/TogetherClient.hpp"
#include "ninja_robot/audio/AudioPlayer.hpp"
#include "ninja_robot/audio/EdgeTTSClient.hpp"
#include "ninja_robot/config/Config.hpp"
#include "ninja_robot/hardware/ArmGestureController.hpp"
#include "ninja_robot/hardware/MotorDriverL298N.hpp"
#include "ninja_robot/hardware/NeckController.hpp"
#include "ninja_robot/hardware/PCA9685.hpp"
#include "ninja_robot/hardware/UltrasonicHCSR04.hpp"

using namespace ninja_robot;

int main(int argc, char* argv[]) {
    std::string mode = (argc > 1) ? argv[1] : "all";
    std::string root = (argc > 2) ? argv[2] : ".";
    RobotConfig cfg = load_config(root);

    std::cout << "=== Ninja Robot Hardware & AI Self-Test (mode=" << mode << ") ===\n";

    if (mode == "neck" || mode == "all") {
        PCA9685 pca(cfg.i2c_device, cfg.i2c_address, cfg.pwm_freq_hz, cfg.servo_min_us, cfg.servo_max_us);
        pca.init();
        std::cout << "PCA9685 status: " << pca.status_string() << "\n";
        NeckController neck(pca, cfg);
        neck.center();
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        std::cout << "Sweeping Neck Pan Left/Right & Tilt Up/Down...\n";
        neck.set_angles(cfg.pan_center_deg - 25.0, cfg.tilt_center_deg);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        neck.set_angles(cfg.pan_center_deg + 25.0, cfg.tilt_center_deg);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        neck.set_angles(cfg.pan_center_deg, cfg.tilt_center_deg - 15.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        neck.set_angles(cfg.pan_center_deg, cfg.tilt_center_deg + 15.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        neck.center();
        pca.disable_all();
    }

    if (mode == "arms") {
        PCA9685 pca(cfg.i2c_device, cfg.i2c_address, cfg.pwm_freq_hz, cfg.servo_min_us, cfg.servo_max_us);
        pca.init();
        ArmGestureController arms(pca, cfg);
        arms.start();
        std::cout << "Testing Hello...\n";
        arms.trigger_gesture(ArmGesture::Hello);
        std::this_thread::sleep_for(std::chrono::seconds(2));
        std::cout << "Testing Namaste...\n";
        arms.trigger_gesture(ArmGesture::Namaste);
        std::this_thread::sleep_for(std::chrono::seconds(2));
        arms.stop();
        pca.disable_all();
    }

    if (mode == "ultrasonic") {
        UltrasonicHCSR04 us(cfg);
        us.start();
        for (int i = 0; i < 10; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            std::cout << "Distance: " << us.distance_cm() << " cm (blocked=" << us.obstacle_detected() << ")\n";
        }
        us.stop();
    }

    if (mode == "tts" || mode == "all") {
        EdgeTTSClient tts(cfg);
        AudioPlayer player(cfg);
        std::vector<uint8_t> mp3;
        std::string err;
        std::string phrase = "Namaste, main " + cfg.robot_name + " hoon. System test successful!";
        if (tts.synthesize_mp3(phrase, mp3, err, true)) {
            std::cout << "[OK] Edge TTS synthesized " << mp3.size() << " bytes (" << cfg.tts_voice << ")\n";
            if (mode == "tts") player.play_mp3_blocking(mp3);
        } else {
            std::cerr << "[FAIL] Edge TTS: " << err << "\n";
            return 1;
        }
    }

    if (mode == "llm" || mode == "all") {
        TogetherClient llm(cfg);
        std::string reply, lang, err;
        std::vector<std::string> cmds;
        if (llm.chat_reply({}, "Rajkumar", "Namaste Anushka, apna intro do.", "", reply, cmds, lang, err)) {
            std::cout << "[OK] Together AI (" << cfg.together_chat_model << ", " << lang << "): " << reply << "\n";
        } else {
            std::cerr << "[FAIL] Together AI: " << err << "\n";
            return 1;
        }
    }

    return 0;
}
