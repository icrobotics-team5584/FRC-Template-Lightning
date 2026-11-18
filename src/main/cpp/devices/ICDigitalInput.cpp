#include "devices/ICDigitalInput.h"

#include <wpi/simulation/DIOSim.hpp>
#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

// WPILib throws on its own if the channel is already in use, so this doesn't need a registry claim
// like the CAN devices do.
ICDigitalInput::ICDigitalInput(std::string_view logPath, int channel)
  : Device(logPath, "DigitalInput"), _input(channel) {
  _telemetryTable.Log("channel", channel);
  UpdateFirstReport();
}

bool ICDigitalInput::Get() const {
  return _report.value;
}

void ICDigitalInput::IterateSim(bool value) {
  wpi::sim::DIOSim{_input}.SetValue(value);
}

void ICDigitalInput::UpdateReport() {
  _report = DigitalInputReport{.value = _input.Get()};
}

void ICDigitalInput::ReplayReport() {
  _report = logging::ReplayFrom<DigitalInputReport>(_logPath + "/report");
}

void ICDigitalInput::UpdateLogs() {
  _telemetryTable.Log("report", _report);
}

}  // namespace devices
