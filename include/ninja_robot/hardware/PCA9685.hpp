#pragma once

#include <array>
#include <mutex>
#include <string>

namespace ninja_robot {

class PCA9685 {
public:
    PCA9685(std::string i2c_device, int address, int pwm_freq_hz,
            int servo_min_us = 500, int servo_max_us = 2500);
    ~PCA9685();

    PCA9685(const PCA9685&) = delete;
    PCA9685& operator=(const PCA9685&) = delete;

    bool init();
    void close();

    bool is_hardware_active() const { return hardware_ready_; }
    std::string status_string() const;

    void set_pwm(int channel, uint16_t on_tick, uint16_t off_tick);
    void set_pulse_us(int channel, double pulse_us);
    void set_servo_angle(int channel, double angle_deg);
    void disable_channel(int channel);
    void disable_all();

    double get_cached_angle(int channel) const;

private:
    bool write_reg(uint8_t reg, uint8_t value);
    bool read_reg(uint8_t reg, uint8_t& value);
    bool set_pwm_freq(int freq_hz);

    std::string i2c_device_;
    int address_;
    int pwm_freq_hz_;
    int servo_min_us_;
    int servo_max_us_;

    int fd_ = -1;
    bool hardware_ready_ = false;
    mutable std::mutex mu_;
    std::array<double, 16> cached_angles_{};
};

}  // namespace ninja_robot
