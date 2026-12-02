// A CTRE Pigeon2 gyro.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/units/angle.hpp>

#include <array>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <optional>
#include <span>
#include <string_view>

#include "devices/ConfigWriter.h"
#include "devices/Device.h"

namespace devices {

// The values a Pigeon2 gyro reports every loop.
struct Pigeon2Report {
  bool isResponding{false};
  // The yaw the gyro sent, before any offset. Counter-clockwise positive. It keeps
  // counting past a full turn instead of wrapping.
  wpi::units::degree_t rawYaw{0};
  wpi::units::degree_t rawPitch{0};
  wpi::units::degree_t rawRoll{0};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("isResponding", report.isResponding);
    run("rawYaw", report.rawYaw);
    run("rawPitch", report.rawPitch);
    run("rawRoll", report.rawRoll);
    run("faultField", report.faultField);
  }
};

class ICPigeon2 : public Device {
 public:
  // Create a Pigeon 2.
  // Throws if another device already uses this CAN ID on this CAN port.
  ICPigeon2(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ctre::phoenix6::configs::Pigeon2Configuration& config);
  ~ICPigeon2() override;

  bool IsResponding() const;
  // Counter-clockwise positive, including any offset. Does not wrap at 360 degrees.
  wpi::units::degree_t GetYaw() const;
  wpi::math::Rotation2d GetRotation2d() const;
  wpi::units::degree_t GetPitch() const;
  wpi::units::degree_t GetRoll() const;
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int GetFaultField() const;

  // Set the current yaw. Change will only be visible from the next robot loop, for the remainder of
  // the current robot loop, GetYaw will not change. Phoenix Tuner won't show the
  // change, because it is kept in code rather than written to the gyro.
  void SetYaw(wpi::units::degree_t newYaw);

  // Turns the simulated gyro by yawChange, counter-clockwise positive.
  void IterateSim(wpi::units::degree_t yawChange);

  // Publishes heading and tilt from the simulator. Heading samples must be less than
  // half a turn apart to keep the raw yaw continuous.
  void SetSimOrientation(
    wpi::math::Rotation2d yaw, wpi::units::degree_t pitch, wpi::units::degree_t roll);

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

  wpi::units::degree_t _yawOffset = 0_deg;
  wpi::units::degree_t _pendingYawOffset = 0_deg;
  std::optional<wpi::units::degree_t> _simYaw;

  // Declared last, so it is destroyed first: its running write uses _pigeon.
  ConfigWriter _configWriter{_logPath};
};

}  // namespace devices
