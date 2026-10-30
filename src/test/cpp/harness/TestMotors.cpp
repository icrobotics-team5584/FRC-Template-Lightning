#include "harness/TestMotors.h"

#include <ctre/phoenix6/core/CoreTalonFX.hpp>

#include "devices/ICMotor.h"
#include "devices/ICSparkConfig.h"

namespace testMotors {

std::unique_ptr<devices::ICMotor> MakeKraken(std::string_view logPath, int canId) {
  return devices::MakeMotor(
    logPath, wpi::CANPort::CAN_S2, canId, ctre::phoenix6::configs::TalonFXConfiguration{});
}

std::unique_ptr<devices::ICMotor> MakeVortex(std::string_view logPath, int canId) {
  return devices::MakeMotor(logPath, wpi::CANPort::CAN_S2, canId, devices::ICSparkFlexConfig{});
}

std::unique_ptr<devices::ICMotor> MakeNeo(std::string_view logPath, int canId) {
  return devices::MakeMotor(logPath, wpi::CANPort::CAN_S2, canId, devices::ICSparkMaxConfig{});
}

}  // namespace testMotors
