#include "harness/TestMotors.h"

#include <ctre/phoenix6/core/CoreTalonFX.hpp>

#include "devices/Motor.h"
#include "devices/SparkConfig.h"

namespace testMotors {

std::unique_ptr<devices::Motor> MakeKraken(std::string_view logPath, int canId) {
  return devices::MakeMotor(
    logPath, wpi::CANPort::CAN_S2, canId, ctre::phoenix6::configs::TalonFXConfiguration{});
}

std::unique_ptr<devices::Motor> MakeVortex(std::string_view logPath, int canId) {
  return devices::MakeMotor(logPath, wpi::CANPort::CAN_S2, canId, devices::spark::FlexConfig{});
}

std::unique_ptr<devices::Motor> MakeNeo(std::string_view logPath, int canId) {
  return devices::MakeMotor(logPath, wpi::CANPort::CAN_S2, canId, devices::spark::MaxConfig{});
}

}  // namespace testMotors
