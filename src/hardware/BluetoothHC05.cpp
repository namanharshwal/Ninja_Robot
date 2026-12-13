#include "ninja_robot/hardware/BluetoothHC05.hpp"

#include <chrono>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <sstream>
#include <termios.h>
#include <unistd.h>

namespace ninja_robot {
namespace {

speed_t to_baud(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: return B9600;
    }
}

}  // namespace

BluetoothHC05::BluetoothHC05(const RobotConfig& cfg) : cfg_(cfg) {}

BluetoothHC05::~BluetoothHC05() {
    stop();
}

bool BluetoothHC05::start() {
    if (running_.load()) return true;

    fd_ = ::open(cfg_.hc05_serial_device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        std::cerr << "[HC-05] Serial port " << cfg_.hc05_serial_device
                  << " not open (" << std::strerror(errno) << "); UART bridge dormant until wired/enabled\n";
        port_open_.store(false);
    } else {
        termios tty{};
        if (tcgetattr(fd_, &tty) == 0) {
            cfsetospeed(&tty, to_baud(cfg_.hc05_baud_rate));
            cfsetispeed(&tty, to_baud(cfg_.hc05_baud_rate));
            tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
            tty.c_iflag &= ~(IGNBRK | IXON | IXOFF | IXANY);
            tty.c_lflag = 0;
            tty.c_oflag = 0;
            tty.c_cc[VMIN] = 0;
            tty.c_cc[VTIME] = 1;
            tty.c_cflag |= (CLOCAL | CREAD);
            tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
            tcsetattr(fd_, TCSANOW, &tty);
            port_open_.store(true);
            std::cout << "[HC-05] Serial bridge listening on " << cfg_.hc05_serial_device
                      << " @ " << cfg_.hc05_baud_rate << " baud\n";
        } else {
            ::close(fd_);
            fd_ = -1;
            port_open_.store(false);
        }
    }

    if (port_open_.load()) {
        running_.store(true);
        reader_ = std::thread(&BluetoothHC05::read_loop, this);
    }
    return port_open_.load();
}

void BluetoothHC05::stop() {
    running_.store(false);
    if (reader_.joinable()) {
        reader_.join();
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    port_open_.store(false);
}

void BluetoothHC05::send_telemetry(const std::string& line) {
    if (!port_open_.load() || fd_ < 0) return;
    std::lock_guard<std::mutex> lock(write_mu_);
    std::string msg = line + "\n";
    (void)::write(fd_, msg.data(), msg.size());
}

void BluetoothHC05::read_loop() {
    std::string buffer;
    char chunk[256];
    while (running_.load()) {
        ssize_t n = ::read(fd_, chunk, sizeof(chunk));
        if (n > 0) {
            buffer.append(chunk, static_cast<size_t>(n));
            size_t pos = 0;
            while ((pos = buffer.find('\n')) != std::string::npos) {
                std::string line = buffer.substr(0, pos);
                buffer.erase(0, pos + 1);
                if (!line.empty() && line.back() == '\r') line.pop_back();
                if (!line.empty()) handle_line(line);
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }
}

void BluetoothHC05::handle_line(const std::string& line) {
    if (!on_cmd_) return;

    // Protocol:
    // J:<vx>,<omega>   -> 360 joystick (-1.0..1.0)
    // G:<name>         -> gesture: hello | namaste | wow | neutral
    // N:<pan>,<tilt>   -> manual neck angles
    // T:<0|1>          -> toggle auto face tracking
    // M:<dir>          -> discrete move: forward | backward | left | right | stop
    // W:<text>         -> speak text via Microsoft female TTS
    // A:<1|0>          -> wake/sleep listening
    // S                -> emergency stop
    RemoteCommand cmd;
    if (line == "S" || line == "STOP") {
        cmd.type = "stop";
        on_cmd_(cmd);
        return;
    }
    if (line.size() < 2 || line[1] != ':') return;

    const char code = line[0];
    const std::string payload = line.substr(2);
    if (code == 'J') {
        auto comma = payload.find(',');
        if (comma != std::string::npos) {
            try {
                cmd.type = "joystick";
                cmd.a = std::stod(payload.substr(0, comma));
                cmd.b = std::stod(payload.substr(comma + 1));
                on_cmd_(cmd);
            } catch (...) {}
        }
    } else if (code == 'G') {
        cmd.type = "gesture";
        cmd.text = payload;
        on_cmd_(cmd);
    } else if (code == 'N') {
        auto comma = payload.find(',');
        if (comma != std::string::npos) {
            try {
                cmd.type = "neck";
                cmd.a = std::stod(payload.substr(0, comma));
                cmd.b = std::stod(payload.substr(comma + 1));
                on_cmd_(cmd);
            } catch (...) {}
        }
    } else if (code == 'T') {
        cmd.type = "track";
        cmd.a = (payload == "1" || payload == "true") ? 1.0 : 0.0;
        on_cmd_(cmd);
    } else if (code == 'M') {
        cmd.type = "move";
        cmd.text = payload;
        on_cmd_(cmd);
    } else if (code == 'W') {
        cmd.type = "speak";
        cmd.text = payload;
        on_cmd_(cmd);
    } else if (code == 'A') {
        cmd.type = "wake";
        cmd.a = (payload == "1" || payload == "true") ? 1.0 : 0.0;
        on_cmd_(cmd);
    } else if (code == 'U' || (line.rfind("AU:", 0) == 0)) {
        const std::string p = (line.rfind("AU:", 0) == 0) ? line.substr(3) : payload;
        cmd.type = "autonomous";
        cmd.a = (p == "1" || p == "true") ? 1.0 : 0.0;
        on_cmd_(cmd);
    } else if (code == 'P' || (line.rfind("PA:", 0) == 0)) {
        const std::string p = (line.rfind("PA:", 0) == 0) ? line.substr(3) : payload;
        cmd.type = "patrol";
        cmd.a = (p == "1" || p == "true") ? 1.0 : 0.0;
        on_cmd_(cmd);
    } else if (code == 'Q') {
        cmd.type = "prompt";
        cmd.text = payload;
        on_cmd_(cmd);
    }
}

}  // namespace ninja_robot
