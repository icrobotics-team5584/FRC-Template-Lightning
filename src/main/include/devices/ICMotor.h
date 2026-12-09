// devices::ICMotor is an interface of functions that all motors, regardless of vendor, can
// implement. MakeMotor builds the right vendor's motor for the config type it's given.
// A subsystem can hold a std::unique_ptr<ICMotor> to choose between vendors.
#pragma once

#include "utilities/BotVars.h"

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/units/voltage.hpp>
#include <wpi/util/Alert.hpp>

#include <memory>
#include <string_view>

#include "devices/Device.h"

namespace ctre::phoenix6::configs {
class TalonFXConfiguration;
}

namespace devices {

// forward declare
struct ICSparkMaxConfig;
struct ICSparkFlexConfig;
struct MotorIntent;

enum class IdleMode { COAST, BRAKE };

// The gain slots the position and velocity targets use. A vendor's own control call can use any
// slot.
constexpr int POSITION_SLOT = 0;
constexpr int VELOCITY_SLOT = 1;

class ICMotor : public Device {
 public:
  ~ICMotor() override;

  // Control requests. All use voltage output, except the explicit duty cycle request.
  virtual void SetVoltage(wpi::units::volt_t volts) = 0;
  virtual void SetDutyCycle(double dutyCycle) = 0;
  virtual void Stop() = 0;
  virtual void SetPositionTarget(
    wpi::units::turn_t target, wpi::units::volt_t arbFeedForward = 0_V) = 0;
  virtual void SetVelocityTarget(
    wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward = 0_V) = 0;
  // The motor controller runs the profile, using the constraints in its vendor config.
  virtual void SetProfiledPositionTarget(
    wpi::units::turn_t target, wpi::units::volt_t arbFeedForward = 0_V) = 0;
  virtual void SetProfiledVelocityTarget(
    wpi::units::turns_per_second_t target, wpi::units::volt_t arbFeedForward = 0_V) = 0;

  // Stops the motor and ignores every control request until Unlock, eg to keep a mechanism still
  // until it has localised. Stop, encoder and config calls still work while locked.
  void Lock();
  void Unlock();
  bool IsLocked() const { return _locked; }

  // True when the mechanism reached the goal, not an intermediate profile point.
  // Always false unless the motor is in that kind of target control.
  virtual bool OnPosTarget(wpi::units::turn_t tolerance) const = 0;
  virtual bool OnVelTarget(wpi::units::turns_per_second_t tolerance) const = 0;

  virtual void SetEncoderPosition(wpi::units::turn_t position) = 0;

  // Quick config setters. Each vendor also has them as tunables, named after its config fields.
  virtual void SetIdleMode(IdleMode mode) = 0;
  virtual void SetStatorCurrentLimit(wpi::units::ampere_t limit) = 0;
  // Turns both soft limits on or off, keeping the thresholds from the vendor config.
  virtual void SetSoftLimitsEnabled(bool enabled) = 0;

  // Reads come from the logged report, never straight off the hardware.
  virtual wpi::units::turn_t GetPosition() const = 0;
  virtual wpi::units::turns_per_second_t GetVelocity() const = 0;
  virtual wpi::units::volt_t GetAppliedVoltage() const = 0;
  virtual wpi::units::ampere_t GetTorqueCurrent() const = 0;
  virtual wpi::units::celsius_t GetTemperature() const = 0;

  // Simulation.
  virtual wpi::units::volt_t GetSimVoltage() = 0;
  virtual void IterateSim(wpi::units::turns_per_second_t velocity, wpi::units::turn_t position) = 0;

  // A write-only pointer to the raw vendor object, for a vendor-only feature.
  // Using it ties the subsystem to that vendor, and it reads live hardware even under replay,
  // where every other read comes from the input log file.
  template <typename T>
  T* As() {
    return static_cast<T*>(Raw());
  }

 protected:
  ICMotor(std::string_view logPath, std::string_view deviceType, wpi::CANPort canPort, int canId);

  virtual void* Raw() = 0;

  // Raises an alert while a closed loop intent uses a slot with no gains, eg velocity control
  // with gains only in slot 0. Call once per loop.
  void UpdateEmptySlotAlert(const MotorIntent& intent, bool isSlotEmpty);

  wpi::CANPort _canPort;
  int _canId;

 private:
  wpi::util::Alert _emptySlotAlert;
  bool _locked = false;
};

// Builds the controller named by the config type
std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ctre::phoenix6::configs::TalonFXConfiguration& config);
std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkMaxConfig& config, const wpi::math::DCMotor& motorModel = wpi::math::DCMotor::NEO());
std::unique_ptr<ICMotor> MakeMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const ICSparkFlexConfig& config,
  const wpi::math::DCMotor& motorModel = wpi::math::DCMotor::NeoVortex());

// Builds the comp bot's motor on the comp bot and the practice bot's motor on the practice bot.
template <typename CompConfig, typename PracticeConfig>
std::unique_ptr<ICMotor> ChooseMotor(std::string_view logPath, wpi::CANPort canPort, int canId,
  const CompConfig& compConfig, const PracticeConfig& practiceConfig) {
  if (botVars::GetRobot() == botVars::COMP) {
    return MakeMotor(logPath, canPort, canId, compConfig);
  }
  return MakeMotor(logPath, canPort, canId, practiceConfig);
}

}  // namespace devices
