// A power distribution board: a REV PDH or a CTRE PDP.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/hardware/power/PowerDistribution.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/voltage.hpp>

#include <string_view>

#include "devices/Device.h"
#include "devices/PowerDistributionReport.h"

namespace devices {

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
