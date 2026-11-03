// A CTRE Pigeon2 gyro.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/units/angle.hpp>

#include <array>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <span>
#include <string_view>

#include "devices/ConfigWriter.h"
#include "devices/Device.h"
#include "devices/Pigeon2Report.h"

namespace devices {

class ICPigeon2 : public Device {
 public:
  // Writes the config, eg the mount pose. Readings already use it when this returns.
  // Throws if another device already uses this CAN ID on this CAN port.
  ICPigeon2(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ctre::phoenix6::configs::Pigeon2Configuration& config);
  ~ICPigeon2() override;

  // Reads come from the logged report, never straight off the hardware.
  bool IsResponding() const;
  // Counter-clockwise positive. It keeps counting past a full turn instead of wrapping.
  wpi::units::degree_t GetYaw() const;
  // The yaw as a Rotation2d.
  wpi::math::Rotation2d GetRotation2d() const;
  wpi::units::degree_t GetPitch() const;
  wpi::units::degree_t GetRoll() const;
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int GetFaultField() const;

  // Tells the gyro its yaw is now newYaw, eg to reset the heading. Waits up to 100 ms for the gyro
  // to confirm. The report still holds the old yaw until the next loop reads the new one.
  void SetYaw(wpi::units::degree_t newYaw);

  // Sets how far the simulated robot has turned since the sim started, counter-clockwise positive.
  // Readings add any SetYaw on top, the same as the real gyro.
  void IterateSim(wpi::units::degree_t yaw);

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;
  std::span<ctre::phoenix6::BaseStatusSignal* const> GetPhoenixSignals() const override;

  // Logs the mount pose config under config/, then queues the config to be written.
  void QueueConfigWrite();

  wpi::CANPort _canPort;
  int _canId;

  ctre::phoenix6::hardware::Pigeon2 _pigeon;

  // Copies of the Pigeon2's signals, refreshed by the device registry each loop.
  // Declared after _pigeon, which has to be built first. Getters refresh by default, but no data
  // has arrived yet, so passing (false) to these skips that refresh and the error it would print.
  ctre::phoenix6::StatusSignal<wpi::units::degree_t> _yaw = _pigeon.GetYaw(false);
  ctre::phoenix6::StatusSignal<wpi::units::degree_t> _pitch = _pigeon.GetPitch(false);
  ctre::phoenix6::StatusSignal<wpi::units::degree_t> _roll = _pigeon.GetRoll(false);
  ctre::phoenix6::StatusSignal<int> _faultField = _pigeon.GetFaultField(false);

  std::array<ctre::phoenix6::BaseStatusSignal*, 4> _signals{&_yaw, &_pitch, &_roll, &_faultField};

  ctre::phoenix6::configs::Pigeon2Configuration _config;

  Pigeon2Report _report{};

  // Declared last, so it is destroyed first: its running write uses _pigeon.
  ConfigWriter _configWriter{_logPath};
};

}  // namespace devices
