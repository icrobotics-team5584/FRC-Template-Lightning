// A copyable mirror of REVLib's SPARK config. Names match REVLib's setters, except gearRatio, which
// REVLib doesn't have.
// An unset field (nullopt) uses REVLib's default when applied with ApplyConfig, unless
// FillIcDefaults() fills in IC's preference. The few fields that aren't optional start at
// their default.
//
// Positions, velocities and gains are in mechanism turns and turns per second, and gains output
// volts, like CTRE's and WPILib's. REVLib only takes motor turns and motor RPM, and its PID
// outputs a duty cycle, so MakeRevConfig converts using gearRatio and voltageCompensation.
#pragma once

#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/voltage.hpp>

#include <memory>
#include <optional>
#include <rev/ClosedLoopTypes.h>
#include <rev/config/SparkFlexConfig.h>
#include <rev/config/SparkMaxConfig.h>
#include <variant>

namespace devices {

// Everything both SPARK models share. ICSparkMaxConfig and ICSparkFlexConfig add their own encoder
// port.
struct ICSparkConfig {
  struct AbsoluteEncoder {
    std::optional<bool> inverted;
    std::optional<wpi::units::turn_t> zeroOffset;
    std::optional<int> averageDepth;
    std::optional<double> startPulseUs;
    std::optional<double> endPulseUs;
    // Shifts the reported range away from the default [0, 1) turns. Takes -0.5 to 0.5 turns.
    std::optional<wpi::units::turn_t> rangeOffset;
  };

  struct AnalogSensor {
    std::optional<bool> inverted;
  };

  // REVLib has no slot object: it takes the slot as an argument on every gain setter. Grouping a
  // slot's gains together instead keeps one tuning in one place, and matches CTRE's Slot0Configs.
  // Each control mode has its own slot type, holding only the fields REV uses in that mode.
  // Slots 0 and 2 are for position control, and 1 and 3 for velocity control.
  struct ClosedLoop {
    // Used by position and MAXMotion position control
    struct PositionSlot {
      struct FeedForward {
        std::optional<double> kS;
        // Only used by MAXMotion. Volts per mechanism turn per second.
        // THIS WILL BE CONVERTED TO MOTOR UNITS BEFORE BEING SENT TO THE HARDWARE, SO HARDWARE
        // CLIENT WILL SHOW DIFFERENT VALUES.
        std::optional<double> kV;
        // Only used by MAXMotion. Volts per mechanism turn per second squared.
        // CONVERTED TO MOTOR UNITS, LIKE kV.
        std::optional<double> kA;
        // Use one of kG (elevator) or kCos (arm).
        std::optional<double> kG;
        std::optional<double> kCos;
        // Arm turns per mechanism turn. Defaults to 1 when kCos is set.
        // CONVERTED TO MOTOR UNITS, LIKE kV.
        std::optional<double> kCosRatio;
      };

      struct MAXMotion {
        std::optional<wpi::units::turns_per_second_t> cruiseVelocity;
        std::optional<wpi::units::turns_per_second_squared_t> maxAcceleration;
        std::optional<wpi::units::turn_t> allowedProfileError;
      };

      // P, I and D are volts per mechanism turn of error.
      // THIS WILL BE CONVERTED TO MOTOR UNITS BEFORE BEING SENT TO THE HARDWARE, SO HARDWARE CLIENT
      // WILL SHOW DIFFERENT VALUES.
      // I and D use a 1 ms time step.
      std::optional<double> p;
      // CONVERTED TO MOTOR UNITS, LIKE p.
      std::optional<double> i;
      // CONVERTED TO MOTOR UNITS, LIKE p.
      std::optional<double> d;
      std::optional<double> dFilter;
      std::optional<wpi::units::turn_t> iZone;
      std::optional<double> minOutput;
      std::optional<double> maxOutput;
      // Passed to REVLib unconverted. REV doesn't document its units.
      std::optional<double> iMaxAccum;
      std::optional<wpi::units::turn_t> allowedClosedLoopError;
      FeedForward feedForward;
      MAXMotion maxMotion;
    };

    // Used by velocity and MAXMotion velocity control
    struct VelocitySlot {
      struct FeedForward {
        std::optional<double> kS;
        // Volts per mechanism turn per second.
        // THIS WILL BE CONVERTED TO MOTOR UNITS BEFORE BEING SENT TO THE HARDWARE, SO HARDWARE
        // CLIENT WILL SHOW DIFFERENT VALUES.
        std::optional<double> kV;
        // Only used by MAXMotion. Volts per mechanism turn per second squared.
        // CONVERTED TO MOTOR UNITS, LIKE kV.
        std::optional<double> kA;
      };

      // MAXMotion velocity ignores cruise velocity, so any setpoint is reachable.
      struct MAXMotion {
        std::optional<wpi::units::turns_per_second_squared_t> maxAcceleration;
      };

      // P, I and D are volts per mechanism turn per second of error.
      // THIS WILL BE CONVERTED TO MOTOR UNITS BEFORE BEING SENT TO THE HARDWARE, SO HARDWARE CLIENT
      // WILL SHOW DIFFERENT VALUES.
      // I and D use a 1 ms time step.
      std::optional<double> p;
      // CONVERTED TO MOTOR UNITS, LIKE p.
      std::optional<double> i;
      // CONVERTED TO MOTOR UNITS, LIKE p.
      std::optional<double> d;
      std::optional<double> dFilter;
      std::optional<wpi::units::turns_per_second_t> iZone;
      std::optional<double> minOutput;
      std::optional<double> maxOutput;
      // Passed to REVLib unconverted. REV doesn't document its units.
      std::optional<double> iMaxAccum;
      FeedForward feedForward;
      MAXMotion maxMotion;
    };

    // Used by ICMotor's position targets.
    PositionSlot slot0;
    // Used by ICMotor's velocity targets.
    VelocitySlot slot1;
    PositionSlot slot2;
    VelocitySlot slot3;
    std::optional<bool> positionWrappingEnabled;
    std::optional<rev::spark::FeedbackSensor> feedbackSensor;
    // Only read when feedbackSensor is a detached encoder.
    std::optional<int> detachedEncoderDeviceId;
  };

  struct Encoder {
    std::optional<int> countsPerRevolution;
    std::optional<bool> inverted;
    std::optional<int> quadratureAverageDepth;
    std::optional<wpi::units::millisecond_t> quadratureMeasurementPeriod;
  };

  struct LimitSwitch {
    // Only the two ...AndSetPosition behaviours read the position and sensor fields below.
    std::optional<rev::spark::LimitSwitchConfig::Behavior> forwardLimitSwitchTriggerBehavior;
    std::optional<rev::spark::LimitSwitchConfig::Type> forwardLimitSwitchType;
    std::optional<wpi::units::turn_t> forwardLimitSwitchPosition;
    std::optional<rev::spark::LimitSwitchConfig::Behavior> reverseLimitSwitchTriggerBehavior;
    std::optional<rev::spark::LimitSwitchConfig::Type> reverseLimitSwitchType;
    std::optional<wpi::units::turn_t> reverseLimitSwitchPosition;
    std::optional<rev::spark::FeedbackSensor> limitSwitchPositionSensor;
  };

  // Note: several signals share one status frame, and REVLib gives that frame the smallest period
  // asked for, so raising the period for one signal will do nothing if there are other signals in
  // the same frame with a smaller period. See:
  // https://docs.revrobotics.com/brushless/spark-max/control-interfaces#periodic-status-frames
  struct Signals {
    std::optional<wpi::units::millisecond_t> faultsPeriod;
    std::optional<wpi::units::millisecond_t> warningsPeriod;
    std::optional<wpi::units::millisecond_t> maxMotionSetpointPositionPeriod;
    std::optional<wpi::units::millisecond_t> maxMotionSetpointVelocityPeriod;
  };

  struct SoftLimit {
    std::optional<wpi::units::turn_t> forwardSoftLimit;
    std::optional<bool> forwardSoftLimitEnabled;
    std::optional<wpi::units::turn_t> reverseSoftLimit;
    std::optional<bool> reverseSoftLimitEnabled;
  };

  // REV sets these three together, so they are one optional. The defaults match REV's setter.
  struct SmartCurrentLimit {
    wpi::units::ampere_t stallLimit;
    wpi::units::ampere_t freeLimit{0};
    wpi::units::revolutions_per_minute_t limitRpm{20000};
  };

  struct SecondaryCurrentLimit {
    wpi::units::ampere_t limit;
    int chopCycles{0};
  };

  struct Follower {
    int leaderCanId;
    bool invert{false};
  };

  // Motor turns per mechanism turn.
  double gearRatio{1.0};
  // Not optional, because a reset doesn't restore idle mode. If it were unset, the motor would keep
  // its last idle mode.
  rev::spark::SparkBaseConfig::IdleMode idleMode{rev::spark::SparkBaseConfig::IdleMode::kCoast};
  std::optional<bool> inverted;
  std::optional<SmartCurrentLimit> smartCurrentLimit;
  std::optional<SecondaryCurrentLimit> secondaryCurrentLimit;
  std::optional<wpi::units::degree_t> advanceCommutation;
  std::optional<wpi::units::second_t> openLoopRampRate;
  std::optional<wpi::units::second_t> closedLoopRampRate;
  // The voltage a duty cycle of 1 outputs, whatever the battery reads. PID gains are converted to
  // duty cycle with it, so it is always on to keep them steady as the battery sags. REV's own
  // default is off.
  wpi::units::volt_t voltageCompensation{12};
  std::optional<Follower> follow;
  AbsoluteEncoder absoluteEncoder;
  AnalogSensor analogSensor;
  ClosedLoop closedLoop;
  Encoder encoder;
  LimitSwitch limitSwitch;
  Signals signals;
  SoftLimit softLimit;
};

// The two models differ only in their auxiliary encoder port.
struct ICSparkMaxConfig {
  struct AlternateEncoder {
    std::optional<int> countsPerRevolution;
    std::optional<bool> inverted;
    std::optional<int> averageDepth;
    std::optional<wpi::units::millisecond_t> measurementPeriod;
  };

  ICSparkConfig base;
  AlternateEncoder alternateEncoder;
};

struct ICSparkFlexConfig {
  struct ExternalEncoder {
    std::optional<int> countsPerRevolution;
    std::optional<bool> inverted;
    std::optional<int> averageDepth;
    std::optional<wpi::units::millisecond_t> measurementPeriod;
  };

  ICSparkConfig base;
  ExternalEncoder externalEncoder;
};

// Fill a config's unset fields with IC's preferred defaults. A few signals are sped up to every
// 20ms.
// ICSpark::ApplyConfig calls this for you.
void FillIcDefaults(ICSparkConfig& config);

// Fill the unset fields that ICSpark logs with REV's default values, so every logged field has
// a known value. Doesn't change what the SPARK runs: ApplyConfig resets these fields to REV's
// defaults anyway.
// ICSpark::ApplyConfig calls this for you.
void FillLoggedRevDefaults(ICSparkConfig& config);

// Throws invalid_argument if gearRatio or voltageCompensation isn't finite and positive, as the
// conversion to motor units needs both.
void CheckConversion(const ICSparkConfig& config);

// The auxiliary encoder port, the only part of a config that differs between the two models.
using SparkEncoderPort =
  std::variant<ICSparkMaxConfig::AlternateEncoder, ICSparkFlexConfig::ExternalEncoder>;

// Makes REVLib's config from every set field, converted to motor units. Returns a SparkMaxConfig or
// SparkFlexConfig to match the encoder port. Throws like CheckConversion.
std::unique_ptr<rev::spark::SparkBaseConfig> MakeRevConfig(
  const ICSparkConfig& base, const SparkEncoderPort& encoderPort);

}  // namespace devices
