#pragma once

#include <algorithm>
#include <cmath>

#include "components/i2c_general.hpp"

namespace trekking_drive {

struct Limits {
    float wheelbase_m;
    float rear_track_m;
    float wheel_radius_m;
    float max_steer_rad;
    float max_speed_m_s;
    float max_wheel_rad_s;
};

struct Targets {
    float left_rad_s = 0.0f;
    float right_rad_s = 0.0f;
    float steer_rad = 0.0f;
};

inline Targets targets_from_command(const trekking_i2c::CommandPacket& command, const Limits& limits) {
    using trekking_i2c::DriveMode;
    Targets targets{};
    if (command.mode == DriveMode::velocity_diff_rad_s) {
        targets = {command.a, command.b, 0.0f};
    } else if (command.mode == DriveMode::ackermann_v_steer) {
        const float speed = std::clamp(command.a, -limits.max_speed_m_s, limits.max_speed_m_s);
        const float steer = std::clamp(command.b, -limits.max_steer_rad, limits.max_steer_rad);
        const float ratio = limits.rear_track_m * std::tan(steer) / (2.0f * limits.wheelbase_m);
        targets = {speed * (1.0f - ratio) / limits.wheel_radius_m,
                   speed * (1.0f + ratio) / limits.wheel_radius_m, steer};
    }
    const float peak = std::max(std::abs(targets.left_rad_s), std::abs(targets.right_rad_s));
    if (peak > limits.max_wheel_rad_s) {
        const float reduction = limits.max_wheel_rad_s / peak;
        targets.left_rad_s *= reduction;
        targets.right_rad_s *= reduction;
    }
    return targets;
}

class DriveControl {
public:
    explicit DriveControl(int64_t timeout_us) : timeout_us_(timeout_us) {}

    void receive(const trekking_i2c::CommandPacket& command, int64_t timestamp_us) {
        expire(timestamp_us);
        if (command.mode == trekking_i2c::DriveMode::stop_estop) {
            fail(trekking_i2c::estop_active);
        } else if (flags_ == 0) {
            command_ = command;
            last_valid_us_ = timestamp_us;
            received_ = true;
        }
    }

    void expire(int64_t now_us) {
        if (received_ && now_us - last_valid_us_ >= timeout_us_) {
            fail(trekking_i2c::watchdog_tripped);
        }
    }

    void fail(uint16_t flag) { flags_ |= flag; }
    bool ready() const { return received_ && flags_ == 0; }
    uint16_t flags() const { return flags_; }
    const trekking_i2c::CommandPacket& command() const { return command_; }

private:
    int64_t timeout_us_;
    int64_t last_valid_us_ = 0;
    uint16_t flags_ = 0;
    bool received_ = false;
    trekking_i2c::CommandPacket command_{};
};

}  // namespace trekking_drive
