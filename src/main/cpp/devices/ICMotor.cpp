#include "devices/ICMotor.h"

#include <format>

#include "devices/DeviceRegistry.h"
#include "devices/ICSpark.h"
#include "devices/ICTalonFX.h"
#include "devices/MotorIntent.h"
#include "utilities/BotVars.h"

namespace devices {

ICMotor::ICMotor(
  std::string_view logPath, std::string_view deviceType, wpi::CANPort canPort, int canId)
  : Device(logPath, deviceType),
    _canPort(canPort),
    _canId(canId),
    _emptySlotAlert(_logPath + "/emptySlot", "", wpi::util::Alert::Level::MEDIUM) {
  registry::ClaimCanId(_canPort, _canId, logPath);
}

ICMotor::~ICMotor() {
  registry::ReleaseCanId(_canPort, _canId);
}

void ICMotor::Lock() {
  _locked = true;
  Stop();
}

void ICMotor::Unlock() {
  _locked = false;
}

void ICMotor::UpdateEmptySlotAlert(const MotorIntent& intent, bool isSlotEmpty) {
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

std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::TalonFXConfiguration& config) {
  return std::make_unique<ICTalonFX>(logPath, canPort, canId, config);
}

std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkMaxConfig& config, const wpi::math::DCMotor& motorModel) {
  return std::make_unique<ICSparkMax>(logPath, canPort, canId, config, motorModel);
}

std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkFlexConfig& config, const wpi::math::DCMotor& motorModel) {
  return std::make_unique<ICSparkFlex>(logPath, canPort, canId, config, motorModel);
}

template <typename CompConfig, typename PracticeConfig>
std::unique_ptr<ICMotor> ChooseMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const CompConfig& compConfig, const PractieConfig& practiceConfig) {
    if (botVars::GetRobot() == botVars::COMP) {
      return MakeMotor(logPath, canPort, canId, compConfig);
    }
    return MakeMotor(logPath, canPort, canID, practiceConfig);
}

}  // namespace devices
