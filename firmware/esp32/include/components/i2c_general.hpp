#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace trekking_i2c {

constexpr uint16_t address = 0x42;
constexpr uint8_t status_register = 0x01;
constexpr uint8_t command_register = 0x10;

enum class DriveMode : uint8_t {
    stop_estop = 0,
    velocity_diff_rad_s = 1,
    ackermann_v_steer = 2,
};

enum StatusFlag : uint16_t {
    motor_enabled = 1 << 0,
    watchdog_tripped = 1 << 1,
    estop_active = 1 << 2,
    crc_error_last_rx = 1 << 3,
    encoder_fault = 1 << 4,
};

// Wire layout: ESP32 and the test host are little-endian.
struct __attribute__((packed)) CommandPacket {
    uint8_t reg;
    DriveMode mode;
    float a;
    float b;
    uint8_t crc;
};

struct __attribute__((packed)) StatusPacket {
    uint8_t reg;
    uint8_t sequence;
    uint16_t flags;
    int32_t left_ticks;
    int32_t right_ticks;
    uint8_t crc;
};

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
static_assert(sizeof(CommandPacket) == 11);
static_assert(sizeof(StatusPacket) == 13);

inline uint8_t crc8(const uint8_t* bytes, std::size_t count) {
    uint8_t crc = 0;
    for (std::size_t index = 0; index < count; ++index) {
        crc ^= bytes[index];
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
        }
    }
    return crc;
}

enum class DecodeResult { valid, format_error, crc_error };

inline DecodeResult decode_command(const uint8_t* data, std::size_t size, CommandPacket& command) {
    if (size != sizeof(CommandPacket) || data[0] != command_register) {
        return DecodeResult::format_error;
    }
    if (crc8(data, size - 1) != data[size - 1]) {
        return DecodeResult::crc_error;
    }
    CommandPacket candidate{};
    std::memcpy(&candidate, data, sizeof(candidate));
    if (candidate.mode > DriveMode::ackermann_v_steer
        || !std::isfinite(candidate.a) || !std::isfinite(candidate.b)) {
        return DecodeResult::format_error;
    }
    command = candidate;
    return DecodeResult::valid;
}

inline StatusPacket encode_status(uint8_t sequence, uint16_t flags, int32_t left_ticks, int32_t right_ticks) {
    StatusPacket status{status_register, sequence, flags, left_ticks, right_ticks, 0};
    status.crc = crc8(reinterpret_cast<const uint8_t*>(&status), sizeof(status) - 1);
    return status;
}

}  // namespace trekking_i2c
