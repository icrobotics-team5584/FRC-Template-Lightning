#include "devices/ICAbsoluteCANcoder.h"

#include "utilities/replay/Replay.h"

#include <wpi/telemetry/TelemetryTable.hpp>
#include <wpi/units/frequency.hpp>
#include <wpi/units/time.hpp>

#include <string>

#include "devices/DeviceRegistry.h"

namespace devices {

ICAbsoluteCANcoder::ICAbsoluteCANcoder(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::CANcoderConfiguration& config)
  : Device(logPath, "CANcoder"),
    _canPort(canPort),
    _canId(canId),
    _cancoder(canId, ctre::phoenix6::CANBus{canPort}),
    _config(config) {
  registry::ClaimCanId(_canPort, _canId, logPath);
  _telemetryTable.Log("canPort", static_cast<int>(_canPort));
  _telemetryTable.Log("canId", _canId);
  QueueConfigWrite();

  // These are sent a few times a second by default. Sending them faster stops the wait below, which
  // waits for every signal, from taking most of a second.
  ctre::phoenix6::BaseStatusSignal::SetUpdateFrequencyForAll(
    50_Hz, _magnetHealth, _faultField, _supplyVoltage);

  // Waits for the config, then for readings sent after it, so the first report has the magnet
  // offset applied. Under replay, the report comes from the input log file instead.
  if (!replay::IsActive()) {
    _configWriter.WaitUntilLanded(STARTUP_WAIT);
    ctre::phoenix6::BaseStatusSignal::WaitForAll(
      wpi::units::millisecond_t{static_cast<double>(STARTUP_WAIT.count())}, _signals);
  }
  FillFirstReport();
}

ICAbsoluteCANcoder::~ICAbsoluteCANcoder() {
  registry::ReleaseCanId(_canPort, _canId);
}

bool ICAbsoluteCANcoder::IsResponding() const {
  return _report.isResponding;
}
wpi::units::turn_t ICAbsoluteCANcoder::GetAbsolutePosition() const {
  return _report.absolutePosition;
}
wpi::units::turns_per_second_t ICAbsoluteCANcoder::GetVelocity() const {
  return _report.velocity;
}
const std::string& ICAbsoluteCANcoder::GetMagnetHealth() const {
  return _report.magnetHealth;
}
int ICAbsoluteCANcoder::GetFaultField() const {
  return _report.faultField;
}
wpi::units::volt_t ICAbsoluteCANcoder::GetSupplyVoltage() const {
  return _report.supplyVoltage;
}

void ICAbsoluteCANcoder::IterateSim(
  wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) {
  ctre::phoenix6::sim::CANcoderSimState& sim = _cancoder.GetSimState();
  // Phoenix's sim takes the raw angle, before the magnet offset and sensor direction. Telling it
  // the same offset and direction as the config cancels them out, so it reports position as is.
  sim.SensorOffset = _config.MagnetSensor.MagnetOffset;
  sim.Orientation = _config.MagnetSensor.SensorDirection ==
                        ctre::phoenix6::signals::SensorDirectionValue::Clockwise_Positive
                      ? ctre::phoenix6::sim::ChassisReference::Clockwise_Positive
                      : ctre::phoenix6::sim::ChassisReference::CounterClockwise_Positive;
  sim.SetSupplyVoltage(12_V);
  sim.SetRawPosition(position);
  sim.SetVelocity(velocity);
}

void ICAbsoluteCANcoder::UpdateReport() {
  _report = CANcoderReport{
    .isResponding = ctre::phoenix6::BaseStatusSignal::IsAllGood(_signals),
    .absolutePosition = _absolutePosition.GetValue(),
    .velocity = _velocity.GetValue(),
    .magnetHealth = std::string{_magnetHealth.GetValue().ToString()},
    .faultField = _faultField.GetValue(),
    .supplyVoltage = _supplyVoltage.GetValue(),
  };
}

void ICAbsoluteCANcoder::ReplayReport() {
  _report = CANcoderReport::ReplayFrom(_logPath);
}

void ICAbsoluteCANcoder::UpdateLogs() {
  _telemetryTable.Log("report", _report);
  _configWriter.UpdateLogs();
}

std::span<ctre::phoenix6::BaseStatusSignal* const> ICAbsoluteCANcoder::GetPhoenixSignals() const {
  return _signals;
}

void ICAbsoluteCANcoder::QueueConfigWrite() {
  const auto& magnet = _config.MagnetSensor;
  _telemetryTable.Log("config/MagnetSensor/MagnetOffset", magnet.MagnetOffset);
  _telemetryTable.Log(
    "config/MagnetSensor/SensorDirection", std::string{magnet.SensorDirection.ToString()});
  _telemetryTable.Log("config/MagnetSensor/AbsoluteSensorDiscontinuityPoint",
    magnet.AbsoluteSensorDiscontinuityPoint);
  _configWriter.Queue([this, config = _config](bool /*reset*/) {
    return _cancoder.GetConfigurator().Apply(config).IsOK();
  });
}

}  // namespace devices
