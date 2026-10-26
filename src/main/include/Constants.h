#pragma once

#include <wpi/hardware/bus/CANPort.hpp>

#include <ctre/phoenix6/CANBus.hpp>

namespace canbus {
constexpr wpi::CANPort PORT = wpi::CANPort::CAN_S0;
inline const ctre::phoenix6::CANBus DRIVE{PORT};
}  // namespace canbus

namespace canid {
constexpr int DRIVEBASE_FRONT_RIGHT_DRIVE = 1;
constexpr int DRIVEBASE_FRONT_RIGHT_TURN = 2;
constexpr int DRIVEBASE_FRONT_RIGHT_ENCODER = 3;

constexpr int DRIVEBASE_FRONT_LEFT_DRIVE = 4;
constexpr int DRIVEBASE_FRONT_LEFT_TURN = 5;
constexpr int DRIVEBASE_FRONT_LEFT_ENCODER = 6;

constexpr int DRIVEBASE_BACK_RIGHT_DRIVE = 7;
constexpr int DRIVEBASE_BACK_RIGHT_TURN = 8;
constexpr int DRIVEBASE_BACK_RIGHT_ENCODER = 9;

constexpr int DRIVEBASE_BACK_LEFT_DRIVE = 10;
constexpr int DRIVEBASE_BACK_LEFT_TURN = 11;
constexpr int DRIVEBASE_BACK_LEFT_ENCODER = 12;

constexpr int PIGEON_2 = 13;

constexpr int PDH = 40;
}  // namespace canid

namespace dio {
constexpr int BRAKE_COAST_BUTTON = 0;
}

namespace pwm {
constexpr int LED = 0;
}
