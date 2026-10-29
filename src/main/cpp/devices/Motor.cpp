#include "devices/Motor.h"

#include <format>

#include "devices/DeviceRegistry.h"
#include "devices/MotorIntent.h"
#include "devices/SparkMotor.h"
#include "devices/TalonFXMotor.h"

namespace devices {

Motor::Motor(std::string_view logPath, std::string_view deviceType, wpi::CANPort canPort, int canId)
  : Device(logPath, deviceType),
    _canPort(canPort),
    _canId(canId),
    _emptySlotAlert(_logPath + "/emptySlot", "", wpi::util::Alert::Level::MEDIUM) {
  registry::ClaimCanId(_canPort, _canId, logPath);
}

Motor::~Motor() {
  registry::ReleaseCanId(_canPort, _canId);
}

void Motor::UpdateEmptySlotAlert(const MotorIntent& intent, bool isSlotEmpty) {
  std::string_view kind;
  switch (intent.controlType) {
    case ControlType::POSITION_TARGET:
    case ControlType::PROFILED_POSITION_TARGET:
      kind = "Position";
      break;
    case ControlType::VELOCITY_TARGET:
    case ControlType::PROFILED_VELOCITY_TARGET:
      kind = "Velocity";
      break;
    default:
      _emptySlotAlert.Set(false);
      return;
  }
  if (isSlotEmpty) {
    _emptySlotAlert.SetText(std::format(
      "{}: {} control is using slot {}, which has no gains.", _logPath, kind, intent.slot));
  }
  _emptySlotAlert.Set(isSlotEmpty);
}

std::unique_ptr<Motor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::TalonFXConfiguration& config) {
  return std::make_unique<TalonFXMotor>(logPath, canPort, canId, config);
}

std::unique_ptr<Motor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const spark::MaxConfig& config, const wpi::math::DCMotor& motorModel) {
  return std::make_unique<SparkMaxMotor>(logPath, canPort, canId, config, motorModel);
}

std::unique_ptr<Motor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const spark::FlexConfig& config, const wpi::math::DCMotor& motorModel) {
  return std::make_unique<SparkFlexMotor>(logPath, canPort, canId, config, motorModel);
}

}  // namespace devices
