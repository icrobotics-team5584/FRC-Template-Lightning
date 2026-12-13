// The CTRE motor behind the devices::ICMotor interface.
#pragma once

#include <wpi/units/current.hpp>

#include <array>
#include <concepts>
#include <ctre/phoenix6/TalonFX.hpp>
#include <span>
#include <string>
#include <string_view>

#include "devices/ConfigTunables.h"
#include "devices/ConfigWriter.h"
#include "devices/ICMotor.h"
#include "devices/MotorReport.h"
#include "devices/TalonFXIntent.h"

namespace devices {

// What a TalonFX reports every loop, on top of the common MotorReport.
struct TalonFXReport {
  MotorReport common{};
  wpi::units::ampere_t supplyCurrent{0};
  // The exact Phoenix control mode, eg, "MotionMagicVoltage".
  std::string phoenixControlMode{};
  // In the units of the running control mode, eg, turns for position, turns per second for
  // velocity.
  double closedLoopReference{0};
  double closedLoopError{0};
  // Every active fault, packed into one number. Phoenix's GetFault_* signals decode the bits.
  int faultField{0};

  // Lists every field with its name in the log file, starting with the common motor fields.
  // See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    MotorReport::ForEachField(report.common, run);
    run("supplyCurrent", report.supplyCurrent);
    run("phoenixControlMode", report.phoenixControlMode);
    run("closedLoopReference", report.closedLoopReference);
    run("closedLoopError", report.closedLoopError);
    run("faultField", report.faultField);
  }
};

class ICTalonFX : public ICMotor {
 public:
  ICTalonFX(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ctre::phoenix6::configs::TalonFXConfiguration& config);
  ~ICTalonFX() override;

  void SetVoltage(wpi::units::volt_t volts) override;
  void SetDutyCycle(double dutyCycle) override;
  void Stop() override;
  void SetPositionTarget(
    wpi::units::turn_t target, wpi::units::volt_t arbFeedForward = 0_V) override;
  void SetVelocityTarget(
    wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward = 0_V) override;
  void SetProfiledPositionTarget(
    wpi::units::turn_t target, wpi::units::volt_t arbFeedForward = 0_V) override;
  void SetProfiledVelocityTarget(
    wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward = 0_V) override;

  bool OnPosTarget(wpi::units::turn_t tolerance) const override;
  bool OnVelTarget(wpi::units::turns_per_second_t tolerance) const override;

  void SetEncoderPosition(wpi::units::turn_t position) override;
  // Writes the full config, including gear ratio. Can be called again to retune.
  // The gains of all three slots, Motion Magic constraints, neutral mode and stator current limit
  // are also tunable from the dashboard, under tunable/, eg tunable/Slot1/kP.
  void ApplyConfig(const ctre::phoenix6::configs::TalonFXConfiguration& config);
  void SetIdleMode(IdleMode mode) override;
  void SetStatorCurrentLimit(wpi::units::ampere_t limit) override;
  void SetSoftLimitsEnabled(bool enabled) override;

  wpi::units::turn_t GetPosition() const override;
  wpi::units::turns_per_second_t GetVelocity() const override;
  wpi::units::volt_t GetAppliedVoltage() const override;
  wpi::units::ampere_t GetTorqueCurrent() const override;
  wpi::units::ampere_t GetSupplyCurrent() const;
  wpi::units::celsius_t GetTemperature() const override;

  wpi::units::volt_t GetSimVoltage() override;
  void IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) override;

  // Send any Phoenix control request. While locked, sends neutral instead.
  template <typename T>
    requires std::derived_from<T, ctre::phoenix6::controls::ControlRequest>
  void SetControl(const T& request) {
    if (IsLocked()) {
      const ctre::phoenix6::controls::NeutralOut neutral{};
      _intent = MakeIntent(neutral);
      _talon.SetControl(neutral);
      return;
    }
    _intent = MakeIntent(request);
    _talon.SetControl(request);
  }

 private:
  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;
  std::span<ctre::phoenix6::BaseStatusSignal* const> GetPhoenixSignals() const override;
  void* Raw() override;

  // Logs _config and queues it to be written.
  void QueueConfigWrite();
  // Logs the fields of _config that a reader would want when a log looks wrong. They go under
  // config/.
  void LogConfig();
  // Ties every slot's gains, the Motion Magic constraints, neutral mode and stator current limit
  // to _tunables.
  void AddTunables();
  // Writes the whole config if any of its tunables was tuned.
  void ApplyTunes() override;

  ctre::phoenix6::hardware::TalonFX _talon;

  // Copies of the Talon's signals, refreshed by the device registry each loop.
  // Declared after _talon, which has to be built first. Getters refresh by default, but no data
  // has arrived yet, so passing (false) to these skips that refresh and the error it would print.
  ctre::phoenix6::StatusSignal<wpi::units::turn_t> _position = _talon.GetPosition(false);
  ctre::phoenix6::StatusSignal<wpi::units::turns_per_second_t> _velocity =
    _talon.GetVelocity(false);
  ctre::phoenix6::StatusSignal<wpi::units::volt_t> _motorVoltage = _talon.GetMotorVoltage(false);
  ctre::phoenix6::StatusSignal<wpi::units::ampere_t> _torqueCurrent =
    _talon.GetTorqueCurrent(false);
  ctre::phoenix6::StatusSignal<wpi::units::ampere_t> _supplyCurrent =
    _talon.GetSupplyCurrent(false);
  ctre::phoenix6::StatusSignal<wpi::units::celsius_t> _deviceTemp = _talon.GetDeviceTemp(false);
  ctre::phoenix6::StatusSignal<ctre::phoenix6::signals::ControlModeValue> _controlMode =
    _talon.GetControlMode(false);
  ctre::phoenix6::StatusSignal<double> _closedLoopReference = _talon.GetClosedLoopReference(false);
  ctre::phoenix6::StatusSignal<double> _closedLoopReferenceSlope =
    _talon.GetClosedLoopReferenceSlope(false);
  ctre::phoenix6::StatusSignal<double> _closedLoopError = _talon.GetClosedLoopError(false);
  ctre::phoenix6::StatusSignal<int> _faultField = _talon.GetFaultField(false);

  std::array<ctre::phoenix6::BaseStatusSignal*, 11> _signals{&_position, &_velocity, &_motorVoltage,
    &_torqueCurrent, &_supplyCurrent, &_deviceTemp, &_controlMode, &_closedLoopReference,
    &_closedLoopReferenceSlope, &_closedLoopError, &_faultField};

  // The last full config with later adjustments written into it.
  ctre::phoenix6::configs::TalonFXConfiguration _config;

  TalonFXReport _report{};
  TalonFXIntent _intent{};

  ConfigTunables _tunables;

  // Declared last, so it is destroyed first: its running write uses _talon.
  ConfigWriter _configWriter{_logPath};
};

}  // namespace devices
