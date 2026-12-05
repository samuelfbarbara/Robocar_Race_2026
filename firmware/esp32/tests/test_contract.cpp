#include <array>
#include <cassert>
#include <cmath>
#include <iostream>

#include "drive_control.hpp"

using namespace trekking_i2c;

int main() {
    std::array<uint8_t, sizeof(CommandPacket)> input{};
    std::cin.read(reinterpret_cast<char*>(input.data()), input.size());
    assert(std::cin.gcount() == static_cast<std::streamsize>(input.size()));
    CommandPacket decoded{};
    assert(decode_command(input.data(), input.size(), decoded) == DecodeResult::valid);
    assert(decoded.mode == DriveMode::wheel_speeds_and_steer);
    assert(std::abs(decoded.left_rad_s - 2.30154f) < 1e-4f);
    assert(std::abs(decoded.right_rad_s - 3.85231f) < 1e-4f);
    assert(std::abs(decoded.steer_rad - 0.4184669f) < 1e-6f);

    const trekking_drive::Limits limits{0.5236f, 21.99f};
    const auto targets = trekking_drive::targets_from_command(decoded, limits);
    assert(targets.left_rad_s == decoded.left_rad_s);
    assert(targets.right_rad_s == decoded.right_rad_s);
    assert(targets.steer_rad == decoded.steer_rad);
    const CommandPacket out_of_range{command_register, DriveMode::wheel_speeds_and_steer, -30, 60, -0.8, 0};
    const auto limited = trekking_drive::targets_from_command(out_of_range, limits);
    assert(std::abs(limited.right_rad_s - limits.max_wheel_rad_s) < 1e-5f);
    assert(std::abs(2.0f * limited.left_rad_s + limited.right_rad_s) < 1e-5f);
    assert(limited.steer_rad == -limits.max_steer_rad);

    auto bad_crc = input;
    bad_crc.back() ^= 0xff;
    assert(decode_command(bad_crc.data(), bad_crc.size(), decoded) == DecodeResult::crc_error);
    assert(decode_command(input.data(), input.size() - 1, decoded) == DecodeResult::format_error);

    trekking_drive::DriveControl controller(250000);
    controller.expire(2000000);
    assert(!controller.ready() && controller.flags() == 0);
    controller.receive(decoded, 2000000);
    controller.expire(2249999);
    assert(controller.ready());
    controller.expire(2250000);
    assert(!controller.ready() && controller.flags() == watchdog_tripped);
    controller.receive(decoded, 2260000);
    assert(!controller.ready());

    trekking_drive::DriveControl emergency(250000);
    emergency.receive(decoded, 2000000);
    emergency.receive(CommandPacket{command_register, DriveMode::stop_estop, 0, 0, 0, 0}, 2020000);
    emergency.receive(decoded, 2040000);
    assert(!emergency.ready() && emergency.flags() == estop_active);

    const auto status = encode_status(255, motor_enabled | crc_error_last_rx | three_axis_command,
                                      -123456, 2147483647);
    std::cout.write(reinterpret_cast<const char*>(&status), sizeof(status));
}
