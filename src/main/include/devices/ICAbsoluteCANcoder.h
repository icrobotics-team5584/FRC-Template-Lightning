// A CTRE CANcoder, used as an absolute encoder.
#pragma once

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/voltage.hpp>

#include <array>
#include <ctre/phoenix6/CANcoder.hpp>
#include <span>
#include <string>
#include <string_view>

#include "devices/ConfigWriter.h"
#include "devices/Device.h"

namespace devices {

// The values a CANcoder reports every loop.
struct CANcoderReport {
  bool isResponding{false};
  // The angle after the magnet offset, which wraps at the config's discontinuity point.
  wpi::units::turn_t absolutePosition{0};
  wpi::units::turns_per_second_t velocity{0};
  // Phoenix's name for how well it can see the magnet, eg "Magnet_Green".
  std::string magnetHealth{};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};
  wpi::units::volt_t supplyVoltage{0};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    run("isResponding", report.isResponding);
    run("absolutePosition", report.absolutePosition);
    run("velocity", report.velocity);
    run("magnetHealth", report.magnetHealth);
    run("faultField", report.faultField);
    run("supplyVoltage", report.supplyVoltage);
  }
};

class ICAbsoluteCANcoder : public Device {
 public:
  // Writes the config, eg the magnet offset. Readings already use it when this returns.
  // Throws if another device already uses this CAN ID on this CAN port.
  ICAbsoluteCANcoder(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ctre::phoenix6::configs::CANcoderConfiguration& config);
  ~ICAbsoluteCANcoder() override;

  // Reads come from the logged report, never straight off the hardware.
  bool IsResponding() const;
  // The angle after the magnet offset. It wraps at the config's discontinuity point, eg it reads
  // [0, 1) turns when the discontinuity point is 1 turn.
  wpi::units::turn_t GetAbsolutePosition() const;
  wpi::units::turns_per_second_t GetVelocity() const;
  // Phoenix's name for how well it can see the magnet, eg "Magnet_Green".
  const std::string& GetMagnetHealth() const;
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int GetFaultField() const;
  wpi::units::volt_t GetSupplyVoltage() const;

  // Sets what the simulated CANcoder reads. position is the angle it should report, so the caller
  // doesn't need to know the magnet offset or sensor direction.
  void IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position);

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;
  std::span<ctre::phoenix6::BaseStatusSignal* const> GetPhoenixSignals() const override;

  // Logs the magnet sensor config under config/, then queues the config to be written.
  void QueueConfigWrite();

  wpi::CANPort _canPort;
  int _canId;

  ctre::phoenix6::hardware::CANcoder _cancoder;

  // Copies of the CANcoder's signals, refreshed by the device registry each loop.
  // Declared after _cancoder, which has to be built first. Getters refresh by default, but no data
  // has arrived yet, so passing (false) to these skips that refresh and the error it would print.
  ctre::phoenix6::StatusSignal<wpi::units::turn_t> _absolutePosition =
    _cancoder.GetAbsolutePosition(false);
  ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_t> _velocity =
    _cancoder.GetVelocity(false);
  ctre::phoenix6::StatusSignal<ctre::phoenix6::signals::MagnetHealthValue> _magnetHealth =
    _cancoder.GetMagnetHealth(false);
  ctre::phoenix6::StatusSignal<int> _faultField = _cancoder.GetFaultField(false);
  ctre::phoenix6::StatusSignal<wpi::units::volt_t> _supplyVoltage =
    _cancoder.GetSupplyVoltage(false);

  std::array<ctre::phoenix6::BaseStatusSignal*, 5> _signals{
    &_absolutePosition, &_velocity, &_magnetHealth, &_faultField, &_supplyVoltage};

  ctre::phoenix6::configs::CANcoderConfiguration _config;

  CANcoderReport _report{};

  // Declared last, so it is destroyed first: its running write uses _cancoder.
  ConfigWriter _configWriter{_logPath};
};

}  // namespace devices
