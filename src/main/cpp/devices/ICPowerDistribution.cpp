#include "devices/ICPowerDistribution.h"

#include <wpi/simulation/PowerDistributionSim.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

#include <algorithm>
#include <vector>

#include "devices/DeviceRegistry.h"

namespace devices {

ICPowerDistribution::ICPowerDistribution(std::string_view logPath, wpi::CANPort canPort, int canId,
  wpi::PowerDistribution::ModuleType moduleType)
  : Device(logPath, "PowerDistribution"),
    _canPort(canPort),
    _canId(canId),
    _powerDistribution(canPort, canId, moduleType) {
  registry::ClaimCanId(_canPort, _canId, logPath);
  _telemetryTable.Log("canPort", static_cast<int>(_canPort));
  _telemetryTable.Log("canId", _canId);
  _telemetryTable.Log("moduleType", static_cast<int>(moduleType));
  FillFirstReport();
}

ICPowerDistribution::~ICPowerDistribution() {
  registry::ReleaseCanId(_canPort, _canId);
}

wpi::units::volt_t ICPowerDistribution::GetVoltage() const {
  return _report.voltage;
}
wpi::units::ampere_t ICPowerDistribution::GetTotalCurrent() const {
  return _report.totalCurrent;
}
wpi::units::celsius_t ICPowerDistribution::GetTemperature() const {
  return _report.temperature;
}
wpi::units::ampere_t ICPowerDistribution::GetChannelCurrent(int channel) const {
  return wpi::units::ampere_t{_report.channelCurrents.at(channel)};
}

void ICPowerDistribution::IterateSim(wpi::units::volt_t voltage) {
  wpi::sim::PowerDistributionSim{_powerDistribution}.SetVoltage(voltage.value());
}

void ICPowerDistribution::UpdateReport() {
  _report = PowerDistributionReport{
    .voltage = wpi::units::volt_t{_powerDistribution.GetVoltage()},
    .totalCurrent = wpi::units::ampere_t{_powerDistribution.GetTotalCurrent()},
    .temperature = wpi::units::celsius_t{_powerDistribution.GetTemperature()},
  };

  // A real PDP sends only 16 channels, so the last 8 in the report stay at 0.
  const std::vector<double> currents = _powerDistribution.GetAllCurrents();
  std::copy_n(currents.begin(), std::min(currents.size(), _report.channelCurrents.size()),
    _report.channelCurrents.begin());
}

void ICPowerDistribution::ReplayReport() {
  _report = PowerDistributionReport::ReplayFrom(_logPath);
}

void ICPowerDistribution::UpdateLogs() {
  _telemetryTable.Log("report", _report);
}

}  // namespace devices
