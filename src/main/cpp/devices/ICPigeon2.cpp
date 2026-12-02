#include "devices/ICPigeon2.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>

#include "devices/DeviceRegistry.h"

namespace devices {

ICPigeon2::ICPigeon2(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::Pigeon2Configuration& config)
  : Device(logPath, "Pigeon2"),
    _canPort(canPort),
    _canId(canId),
    _pigeon(canId, ctre::phoenix6::CANBus{canPort}),
    _config(config) {
  registry::ClaimCanId(_canPort, _canId, logPath);
  _telemetryTable.Log("canPort", static_cast<int>(_canPort));
  _telemetryTable.Log("canId", _canId);
  QueueConfigWrite();

  // Waits for the config, then for readings sent after it, so the first report has the mount pose
  // applied. Under replay, the report comes from the input log file instead.
  if (!replay::IsActive()) {
    _configWriter.WaitUntilLanded(STARTUP_WAIT);
    ctre::phoenix6::BaseStatusSignal::WaitForAll(STARTUP_WAIT, _signals);
  }
  UpdateFirstReport();
}

ICPigeon2::~ICPigeon2() {
  registry::ReleaseCanId(_canPort, _canId);
}

bool ICPigeon2::IsResponding() const {
  return _report.isResponding;
}
wpi::units::degree_t ICPigeon2::GetYaw() const {
  return _report.rawYaw + _yawOffset;
}
wpi::math::Rotation2d ICPigeon2::GetRotation2d() const {
  return wpi::math::Rotation2d{GetYaw()};
}
wpi::units::degree_t ICPigeon2::GetPitch() const {
  return _report.rawPitch;
}
wpi::units::degree_t ICPigeon2::GetRoll() const {
  return _report.rawRoll;
}
int ICPigeon2::GetFaultField() const {
  return _report.faultField;
}

void ICPigeon2::SetYaw(wpi::units::degree_t newYaw) {
  // _pendingYawOffset will be applied at the start of the next loop, so the yaw stays the same
  // within this loop.
  // A simulated pose reset can publish a new yaw before the Phoenix report catches up.
  _pendingYawOffset = newYaw - _simYaw.value_or(_report.rawYaw);
}

void ICPigeon2::IterateSim(wpi::units::degree_t yawChange) {
  _simYaw = _simYaw.value_or(_report.rawYaw) + yawChange;
  auto& sim = _pigeon.GetSimState();
  sim.SetSupplyVoltage(12_V);
  sim.AddYaw(yawChange);
}

void ICPigeon2::SetSimOrientation(
  wpi::math::Rotation2d yaw, wpi::units::degree_t pitch, wpi::units::degree_t roll) {
  // Add the shortest change in heading so raw yaw stays continuous across ±180 degrees.
  const auto previousYaw = _simYaw.value_or(0_deg);
  _simYaw = previousYaw + (yaw - wpi::math::Rotation2d{previousYaw}).Degrees();
  ctre::phoenix6::sim::Pigeon2SimState& sim = _pigeon.GetSimState();
  sim.SetSupplyVoltage(12_V);
  sim.SetRawYaw(*_simYaw);
  sim.SetPitch(pitch);
  sim.SetRoll(roll);
}

void ICPigeon2::UpdateReport() {
  _report = Pigeon2Report{
    .isResponding = ctre::phoenix6::BaseStatusSignal::IsAllGood(_signals),
    .rawYaw = _yaw.GetValue(),
    .rawPitch = _pitch.GetValue(),
    .rawRoll = _roll.GetValue(),
    .faultField = _faultField.GetValue(),
  };
  _yawOffset = _pendingYawOffset;
}

void ICPigeon2::ReplayReport() {
  _report = logging::ReplayFrom<Pigeon2Report>(_logPath + "/report");
  _yawOffset = _pendingYawOffset;
}

void ICPigeon2::UpdateLogs() {
  _telemetryTable.Log("report", _report);
  _telemetryTable.Log("yawOffset", _yawOffset);
  _telemetryTable.Log("yaw", GetYaw());
  _configWriter.UpdateLogs();
}

std::span<ctre::phoenix6::BaseStatusSignal* const> ICPigeon2::GetPhoenixSignals() const {
  return _signals;
}

void ICPigeon2::QueueConfigWrite() {
  const auto& mountPose = _config.MountPose;
  _telemetryTable.Log("config/MountPose/MountPoseYaw", mountPose.MountPoseYaw);
  _telemetryTable.Log("config/MountPose/MountPosePitch", mountPose.MountPosePitch);
  _telemetryTable.Log("config/MountPose/MountPoseRoll", mountPose.MountPoseRoll);
  _configWriter.Queue([this, config = _config](
                        bool /*reset*/) { return _pigeon.GetConfigurator().Apply(config).IsOK(); });
}

}  // namespace devices
