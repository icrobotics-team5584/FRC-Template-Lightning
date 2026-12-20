// The robot controller itself: its battery reading, its brownout flag and its CAN buses.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/units/voltage.hpp>

#include <ctre/phoenix6/CANBus.hpp>
#include <initializer_list>
#include <string_view>
#include <vector>

#include "devices/Device.h"
#include "devices/RobotControllerReport.h"

namespace devices {

class ICRobotController : public Device {
 public:
  // Create the robot controller device. Build only one, and list every CAN port the robot uses so
  // each one's health gets logged.
  ICRobotController(std::string_view logPath, std::initializer_list<wpi::CANPort> canPorts);

  wpi::units::volt_t GetBatteryVoltage() const;
  bool IsBrownedOut() const;
  // Gets the whole report for this loop, including each CAN bus's health.
  const RobotControllerReport& GetReport() const;

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;

  std::vector<ctre::phoenix6::CANBus> _canBuses;

  RobotControllerReport _report{};
};

}  // namespace devices
