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
  UpdateFirstReport();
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
wpi::units::ampere_t ICPowerDistribution::GetChannelCurrent(int channel) const {
  return wpi::units::ampere_t{_report.channelCurrents.at(channel)};
}

const PowerDistributionReport& ICPowerDistribution::GetReport() const {
  return _report;
}

void ICPowerDistribution::IterateSim(wpi::units::volt_t voltage) {
  wpi::sim::PowerDistributionSim{_powerDistribution}.SetVoltage(voltage.value());
}

void ICPowerDistribution::UpdateReport() {
  _report = PowerDistributionReport{
    .voltage = wpi::units::volt_t{_powerDistribution.GetVoltage()},
    .totalCurrent = wpi::units::ampere_t{_powerDistribution.GetTotalCurrent()},
  };

  // A PDP v1 sends only 16 channels, so the last 8 in the report stay at 0.
  const std::vector<double> currents = _powerDistribution.GetAllCurrents();
  std::copy_n(currents.begin(), std::min(currents.size(), _report.channelCurrents.size()),
    _report.channelCurrents.begin());

  const wpi::PowerDistribution::Faults faults = _powerDistribution.GetFaults();
  _report.brownoutFault = faults.brownout;
  _report.canWarningFault = faults.canWarning;
  _report.hardwareFault = faults.hardwareFault;

  const wpi::PowerDistribution::StickyFaults stickyFaults = _powerDistribution.GetStickyFaults();
  _report.stickyBrownoutFault = stickyFaults.brownout;
  _report.stickyCanWarningFault = stickyFaults.canWarning;
  _report.stickyCanBusOffFault = stickyFaults.canBusOff;
  _report.stickyHardwareFault = stickyFaults.hardwareFault;
  _report.stickyFirmwareFault = stickyFaults.firmwareFault;
  _report.stickyHasReset = stickyFaults.hasReset;

  // GetBreakerFault throws on a channel the board doesn't have, so this stops at the board's count.
  for (size_t channel = 0;
    channel < currents.size() && channel < _report.channelBreakerFaults.size(); channel++) {
    _report.channelBreakerFaults[channel] = faults.GetBreakerFault(static_cast<int>(channel));
    _report.stickyChannelBreakerFaults[channel] =
      stickyFaults.GetBreakerFault(static_cast<int>(channel));
  }
}

void ICPowerDistribution::ReplayReport() {
  _report = logging::ReplayFrom<PowerDistributionReport>(_logPath + "/report");
}

void ICPowerDistribution::UpdateLogs() {
  _telemetryTable.Log("report", _report);
}

}  // namespace devices
