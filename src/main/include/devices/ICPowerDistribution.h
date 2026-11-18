// A power distribution board: a REV PDH or a CTRE PDP.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/hardware/power/PowerDistribution.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include <array>
#include <string_view>

#include "devices/Device.h"

namespace devices {

// The values a power distribution board reports every loop.
struct PowerDistributionReport {
  // The most channels any board has. REV PDH and CTRE PDP 2.0 both have 24. The CTRE PDP v1 has 16.
  static constexpr int MAX_CHANNELS = 24;

  wpi::units::volt_t voltage{0};
  wpi::units::ampere_t totalCurrent{0};
  // The current of each channel in amps. On a PDP v1, the last 8 stay at 0.
  // These are plain numbers because telemetry would log an array of units as text.
  std::array<double, MAX_CHANNELS> channelCurrents{};

  // Faults that are happening right now (REV PDH only).
  std::array<bool, MAX_CHANNELS> channelBreakerFaults{};
  bool brownoutFault{false};
  bool canWarningFault{false};
  bool hardwareFault{false};

  // Faults that have happened since they were last cleared, even if they have since stopped.
  std::array<bool, MAX_CHANNELS> stickyChannelBreakerFaults{};
  bool stickyBrownoutFault{false};
  bool stickyCanWarningFault{false};
  bool stickyCanBusOffFault{false};
  bool stickyHardwareFault{false};
  bool stickyFirmwareFault{false};
  bool stickyHasReset{false};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("voltage", report.voltage);
    run("totalCurrent", report.totalCurrent);
    run("channelCurrents", report.channelCurrents);
    run("channelBreakerFaults", report.channelBreakerFaults);
    run("brownoutFault", report.brownoutFault);
    run("canWarningFault", report.canWarningFault);
    run("hardwareFault", report.hardwareFault);
    run("stickyChannelBreakerFaults", report.stickyChannelBreakerFaults);
    run("stickyBrownoutFault", report.stickyBrownoutFault);
    run("stickyCanWarningFault", report.stickyCanWarningFault);
    run("stickyCanBusOffFault", report.stickyCanBusOffFault);
    run("stickyHardwareFault", report.stickyHardwareFault);
    run("stickyFirmwareFault", report.stickyFirmwareFault);
    run("stickyHasReset", report.stickyHasReset);
  }
};

class ICPowerDistribution : public Device {
 public:
  // Create a power distribution board.
  // Throws if another device already uses this CAN ID on this CAN port.
  ICPowerDistribution(std::string_view logPath, wpi::CANPort canPort, int canId,
    wpi::PowerDistribution::ModuleType moduleType);
  ~ICPowerDistribution() override;

  wpi::units::volt_t GetVoltage() const;
  wpi::units::ampere_t GetTotalCurrent() const;
  // Gets the current of one channel. On a PDP v1, channels 16 to 23 return 0.
  // Throws if the channel is outside 0 to 23.
  wpi::units::ampere_t GetChannelCurrent(int channel) const;
  // Gets the whole report for this loop, including every fault.
  const PowerDistributionReport& GetReport() const;

  // Sets the voltage the simulated board reads on the next loop.
  // The channel currents and faults are not simulated.
  void IterateSim(wpi::units::volt_t voltage);

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;

  wpi::CANPort _canPort;
  int _canId;

  wpi::PowerDistribution _powerDistribution;

  PowerDistributionReport _report{};
};

}  // namespace devices
