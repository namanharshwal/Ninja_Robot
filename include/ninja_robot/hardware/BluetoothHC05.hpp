#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "ninja_robot/config/Config.hpp"

namespace ninja_robot {

struct RemoteCommand {
    std::string type;  // "joystick", "gesture", "neck", "track", "speak", "wake", "stop", "move"
    double a = 0.0;
    double b = 0.0;
    std::string text;
};

class BluetoothHC05 {
public:
    explicit BluetoothHC05(const RobotConfig& cfg);
    ~BluetoothHC05();

    bool start();
    void stop();

    bool is_connected() const { return port_open_.load(); }
    void send_telemetry(const std::string& line);
    void set_command_callback(std::function<void(const RemoteCommand&)> cb) { on_cmd_ = std::move(cb); }

private:
    void read_loop();
    void handle_line(const std::string& line);

    const RobotConfig& cfg_;
    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::atomic<bool> port_open_{false};
    std::mutex write_mu_;
    std::thread reader_;
    std::function<void(const RemoteCommand&)> on_cmd_;
};

}  // namespace ninja_robot
