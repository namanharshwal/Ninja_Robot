#include "ninja_robot/hardware/PCA9685.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <iostream>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace ninja_robot {
namespace {

constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t MODE2 = 0x01;
constexpr uint8_t PRESCALE = 0xFE;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr uint8_t ALL_LED_ON_L = 0xFA;
constexpr uint8_t ALL_LED_OFF_H = 0xFD;

constexpr uint8_t RESTART = 0x80;
constexpr uint8_t SLEEP = 0x10;
constexpr uint8_t ALLCALL = 0x01;
constexpr uint8_t AUTOINC = 0x20;
constexpr uint8_t OUTDRV = 0x04;

}  // namespace

PCA9685::PCA9685(std::string i2c_device, int address, int pwm_freq_hz,
                 int servo_min_us, int servo_max_us)
    : i2c_device_(std::move(i2c_device)),
      address_(address),
      pwm_freq_hz_(pwm_freq_hz),
      servo_min_us_(servo_min_us),
      servo_max_us_(servo_max_us) {
    cached_angles_.fill(90.0);
}

PCA9685::~PCA9685() {
    close();
}

bool PCA9685::init() {
    std::lock_guard<std::mutex> lock(mu_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    hardware_ready_ = false;

    fd_ = ::open(i2c_device_.c_str(), O_RDWR);
    if (fd_ < 0) {
        std::cerr << "[PCA9685] I2C device " << i2c_device_
                  << " unavailable; running in SIMULATION mode (enable I2C via raspi-config)\n";
        return false;
    }

    if (::ioctl(fd_, I2C_SLAVE, address_) < 0) {
        std::cerr << "[PCA9685] Failed ioctl I2C_SLAVE 0x" << std::hex << address_ << std::dec
                  << "; running in SIMULATION mode\n";
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    // Verify chip responds on bus before configuring
    uint8_t mode1 = 0;
    if (!read_reg(MODE1, mode1)) {
        std::cerr << "[PCA9685] No device detected at " << i2c_device_ << " addr 0x"
                  << std::hex << address_ << std::dec << "; running in SIMULATION mode\n";
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    // Configure totem-pole outputs + auto-increment
    if (!write_reg(MODE2, OUTDRV)) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    if (!write_reg(MODE1, ALLCALL | AUTOINC)) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    if (!set_pwm_freq(pwm_freq_hz_)) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    hardware_ready_ = true;
    std::cout << "[PCA9685] Hardware initialized at " << i2c_device_
              << " (0x" << std::hex << address_ << std::dec << ", " << pwm_freq_hz_ << " Hz)\n";
    return true;
}

void PCA9685::close() {
    std::lock_guard<std::mutex> lock(mu_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    hardware_ready_ = false;
}

std::string PCA9685::status_string() const {
    std::lock_guard<std::mutex> lock(mu_);
    return hardware_ready_ ? ("Hardware (" + i2c_device_ + ")") : "Simulated (I2C not detected)";
}

bool PCA9685::write_reg(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    return ::write(fd_, buf, 2) == 2;
}

bool PCA9685::read_reg(uint8_t reg, uint8_t& value) {
    if (::write(fd_, &reg, 1) != 1) {
        return false;
    }
    return ::read(fd_, &value, 1) == 1;
}

bool PCA9685::set_pwm_freq(int freq_hz) {
    double prescaleval = 25000000.0;
    prescaleval /= 4096.0;
    prescaleval /= static_cast<double>(freq_hz);
    prescaleval -= 1.0;
    uint8_t prescale = static_cast<uint8_t>(std::floor(prescaleval + 0.5));

    uint8_t oldmode = 0;
    if (!read_reg(MODE1, oldmode)) return false;
    uint8_t newmode = (oldmode & ~RESTART) | SLEEP;
    if (!write_reg(MODE1, newmode)) return false;
    if (!write_reg(PRESCALE, prescale)) return false;
    if (!write_reg(MODE1, oldmode | AUTOINC)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (!write_reg(MODE1, oldmode | RESTART | AUTOINC)) return false;
    return true;
}

void PCA9685::set_pwm(int channel, uint16_t on_tick, uint16_t off_tick) {
    if (channel < 0 || channel > 15) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (!hardware_ready_ || fd_ < 0) return;

    uint8_t buf[5] = {
        static_cast<uint8_t>(LED0_ON_L + 4 * channel),
        static_cast<uint8_t>(on_tick & 0xFF),
        static_cast<uint8_t>((on_tick >> 8) & 0x0F),
        static_cast<uint8_t>(off_tick & 0xFF),
        static_cast<uint8_t>((off_tick >> 8) & 0x0F),
    };
    if (::write(fd_, buf, 5) != 5) {
        std::cerr << "[PCA9685] I2C write failed on channel " << channel << "\n";
    }
}

void PCA9685::set_pulse_us(int channel, double pulse_us) {
    const double period_us = 1000000.0 / static_cast<double>(pwm_freq_hz_);
    const double ticks_f = (pulse_us / period_us) * 4096.0;
    uint16_t width_ticks = static_cast<uint16_t>(std::clamp(std::lround(ticks_f), 0L, 4095L));
    // Stagger PWM rising edge per channel (2.5ms offset) to eliminate shared 5V PSU current spikes
    uint16_t on_tick = static_cast<uint16_t>((channel % 8) * 512);
    uint16_t off_tick = static_cast<uint16_t>((on_tick + width_ticks) & 0x0FFF);
    set_pwm(channel, on_tick, off_tick);
}

void PCA9685::set_servo_angle(int channel, double angle_deg) {
    if (channel < 0 || channel > 15) return;
    angle_deg = std::clamp(angle_deg, 0.0, 180.0);
    {
        std::lock_guard<std::mutex> lock(mu_);
        cached_angles_[static_cast<size_t>(channel)] = angle_deg;
    }
    const double pulse_us =
        servo_min_us_ + (angle_deg / 180.0) * static_cast<double>(servo_max_us_ - servo_min_us_);
    set_pulse_us(channel, pulse_us);
}

void PCA9685::disable_channel(int channel) {
    if (channel < 0 || channel > 15) return;
    std::lock_guard<std::mutex> lock(mu_);
    if (!hardware_ready_ || fd_ < 0) return;
    uint8_t buf[5] = {
        static_cast<uint8_t>(LED0_ON_L + 4 * channel),
        0x00, 0x00, 0x00, 0x10  // Full OFF bit
    };
    (void)::write(fd_, buf, 5);
}

void PCA9685::disable_all() {
    std::lock_guard<std::mutex> lock(mu_);
    if (!hardware_ready_ || fd_ < 0) return;
    write_reg(ALL_LED_ON_L, 0);
    write_reg(ALL_LED_OFF_H, 0x10);
}

double PCA9685::get_cached_angle(int channel) const {
    if (channel < 0 || channel > 15) return 90.0;
    std::lock_guard<std::mutex> lock(mu_);
    return cached_angles_[static_cast<size_t>(channel)];
}

}  // namespace ninja_robot
