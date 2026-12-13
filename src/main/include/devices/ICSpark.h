// Shared controls for SPARK MAX and Flex. Construct an ICSparkMax or ICSparkFlex.
#pragma once

#include <wpi/math/system/DCMotor.hpp>

#include <memory>
#include <rev/SparkBase.h>
#include <rev/SparkSim.h>
#include <string_view>

#include "devices/ConfigTunables.h"
#include "devices/ConfigWriter.h"
#include "devices/ICMotor.h"
#include "devices/ICSparkConfig.h"
#include "devices/MotorReport.h"
#include "devices/SparkIntent.h"

namespace devices {

// What a SPARK reports every loop, on top of the common MotorReport.
struct SparkReport {
  MotorReport common{};
  // Every active fault and warning, packed into one number each.
  // rev::spark::SparkBase::Faults(int) and Warnings(int) decode the bits.
  int faults{0};
  int warnings{0};

  // Lists every field with its name in the log file, starting with the common motor fields.
  // See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) {
    MotorReport::ForEachField(report.common, run);
    run("faults", report.faults);
    run("warnings", report.warnings);
  }
};

class ICSpark : public ICMotor {
 public:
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

  void SetIdleMode(IdleMode mode) override;
  // Set the stator current limit in amperes. REV only accepts whole amperes (no decimals).
  void SetStatorCurrentLimit(wpi::units::ampere_t limit) override;
  void SetSoftLimitsEnabled(bool enabled) override;

  wpi::units::turn_t GetPosition() const override;
  wpi::units::turns_per_second_t GetVelocity() const override;
  wpi::units::volt_t GetAppliedVoltage() const override;
  wpi::units::ampere_t GetTorqueCurrent() const override;
  wpi::units::celsius_t GetTemperature() const override;

  wpi::units::volt_t GetSimVoltage() override;
  void IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) override;

  // Send any REV setpoint. While locked, stops the motor instead.
  // Position and velocity are in mechanism turns and turns per second.
  // Use slot 0 or 2 for position control and 1 or 3 for velocity control, as the config's gains
  // for each slot are converted for that kind of control.
  void SetSetpoint(double setpoint, rev::spark::SparkLowLevel::ControlType type,
    rev::spark::ClosedLoopSlot slot = rev::spark::ClosedLoopSlot::kSlot0,
    wpi::units::volt_t arbFeedForward = 0_V);

 protected:
  // Each model passes in its own REV device and encoder port, then applies the config.
  ICSpark(std::string_view logPath, std::string_view deviceType, wpi::CANPort canPort, int canId,
    std::unique_ptr<rev::spark::SparkBase> spark, const wpi::math::DCMotor& motorModel,
    const ICSparkConfig& config, const SparkEncoderPort& encoderPort);
  // Throws invalid_argument if the conversion to motor units is invalid.
  void ApplyConfig(const ICSparkConfig& config, const SparkEncoderPort& encoderPort);

 private:
  // Logs the config and queues it to be written. If this write asks for a reset, the reset still
  // happens even if a newer write replaces this one before it lands.
  void QueueConfigWrite(rev::ResetMode resetMode);
  // Logs the set fields of _config that a reader would want when a log looks wrong. They go under
  // config/.
  void LogConfig();
  // Ties the closed loop gains, MAXMotion constraints, idle mode and current limit to _tunables.
  void AddTunables();
  // Writes the whole config if any of its tunables was tuned.
  void ApplyTunes() override;

  void UpdateReport() override;
  void ReplayReport() override;
  void UpdateLogs() override;
  void* Raw() override;

  std::unique_ptr<rev::spark::SparkBase> _spark;

  // SparkSim keeps a pointer to this, so it is declared before _sim and never reassigned.
  wpi::math::DCMotor _motorModel;
  rev::spark::SparkSim _sim;

  // The applied config, with IC's defaults filled in.
  ICSparkConfig _config;
  SparkEncoderPort _encoderPort;

  SparkReport _report{};
  SparkIntent _intent{};

  ConfigTunables _tunables;

  // Declared last, so it is destroyed first: its running write uses _spark.
  ConfigWriter _configWriter{_logPath};
};

class ICSparkMax final : public ICSpark {
 public:
  /**
   * Create a Spark MAX motor controller
   *
   * @param logPath The path to use for logging telemetry and tunables
   * @param canPort The CAN port to use for the controller
   * @param canId The CAN ID to use for the controller
   * @param config The config to use for the controller (can be adjusted later with ApplyConfig)
   * @param motorModel For simulation and for calculating torque current. Do not include gearbox
   * (ie, don't use .WithReduction())
   */
  ICSparkMax(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ICSparkMaxConfig& config,
    const wpi::math::DCMotor& motorModel = wpi::math::DCMotor::NEO());

  // Resets safe parameters and writes the full config.
  // Any SPARK write made while the robot is disabled is also persisted to flash.
  void ApplyConfig(const ICSparkMaxConfig& config);
};

class ICSparkFlex final : public ICSpark {
 public:
  /**
   * Create a Spark Flex motor controller
   *
   * @param logPath The path to use for logging telemetry and tunables
   * @param canPort The CAN port to use for the controller
   * @param canId The CAN ID to use for the controller
   * @param config The config to use for the controller (can be adjusted later with ApplyConfig)
   * @param motorModel For simulation and for calculating torque current. Do not include gearbox
   * (ie, don't use .WithReduction())
   */
  ICSparkFlex(std::string_view logPath, wpi::CANPort canPort, int canId,
    const ICSparkFlexConfig& config,
    const wpi::math::DCMotor& motorModel = wpi::math::DCMotor::NeoVortex());

  // Resets safe parameters and writes the full config.
  // Any SPARK write made while the robot is disabled is also persisted to flash.
  void ApplyConfig(const ICSparkFlexConfig& config);
};

}  // namespace devices
