#include "devices/ICSparkConfig.h"

#include <cmath>
#include <stdexcept>

namespace devices {

namespace {

using rev::spark::ClosedLoopSlot;

template <typename T>
void FillIfUnset(std::optional<T>& field, const T& value) {
  if (!field) {
    field = value;
  }
}

// Fills the fields both slot types have. errorScale is how many REV error units (motor turns, or
// motor RPM) equal one of our units. Our gains are volts per unit of error and REV's are duty cycle
// per unit, so they're divided by errorScale and by the volts a duty cycle of 1 outputs.
void FillSharedSlotFields(const auto& from, double errorScale, double gearRatio,
  wpi::units::volt_t voltageCompensation, rev::spark::ClosedLoopConfig& to, ClosedLoopSlot slot) {
  const double gainScale = errorScale * voltageCompensation.value();
  if (from.p) {
    to.P(*from.p / gainScale, slot);
  }
  if (from.i) {
    to.I(*from.i / gainScale, slot);
  }
  if (from.d) {
    to.D(*from.d / gainScale, slot);
  }
  if (from.dFilter) {
    to.DFilter(*from.dFilter, slot);
  }
  if (from.minOutput) {
    to.MinOutput(*from.minOutput, slot);
  }
  if (from.maxOutput) {
    to.MaxOutput(*from.maxOutput, slot);
  }
  if (from.iMaxAccum) {
    to.IMaxAccum(*from.iMaxAccum, slot);
  }

  const auto& feedForward = from.feedForward;
  if (feedForward.kS) {
    to.feedForward.kS(*feedForward.kS, slot);
  }
  // kV and kA are volts per unit of velocity, and per unit of velocity per second.
  const double rpmPerTps = wpi::units::revolutions_per_minute_t{1_tps * gearRatio}.value();
  if (feedForward.kV) {
    to.feedForward.kV(*feedForward.kV / rpmPerTps, slot);
  }
  if (feedForward.kA) {
    to.feedForward.kA(*feedForward.kA / rpmPerTps, slot);
  }

  if (from.maxMotion.maxAcceleration) {
    // This is in RPM per second, so it converts the same way as a velocity.
    const wpi::units::turns_per_second_t velocityGainedPerSecond =
      *from.maxMotion.maxAcceleration * 1_s;
    to.maxMotion.MaxAcceleration(
      wpi::units::revolutions_per_minute_t{velocityGainedPerSecond * gearRatio}.value(), slot);
  }
}

void FillPositionSlot(const ICSparkConfig::ClosedLoop::PositionSlot& from,
  rev::spark::ClosedLoopConfig& to, ClosedLoopSlot slot, double gearRatio,
  wpi::units::volt_t voltageCompensation) {
  FillSharedSlotFields(from, gearRatio, gearRatio, voltageCompensation, to, slot);
  if (from.iZone) {
    to.IZone(from.iZone->value() * gearRatio, slot);
  }
  if (from.allowedClosedLoopError) {
    to.AllowedClosedLoopError(from.allowedClosedLoopError->value() * gearRatio, slot);
  }

  const auto& feedForward = from.feedForward;
  if (feedForward.kG) {
    to.feedForward.kG(*feedForward.kG, slot);
  }
  if (feedForward.kCos) {
    to.feedForward.kCos(*feedForward.kCos, slot);
  }
  if (feedForward.kCos || feedForward.kCosRatio) {
    // REV multiplies the position by this to get the arm's rotations. The position is now in
    // motor turns, so the ratio divides by the gearing. REV's default of 1 would only be right
    // with no gearing, so kCos always sends the ratio.
    to.feedForward.kCosRatio(feedForward.kCosRatio.value_or(1.0) / gearRatio, slot);
  }

  const auto& maxMotion = from.maxMotion;
  if (maxMotion.cruiseVelocity) {
    to.maxMotion.CruiseVelocity(
      wpi::units::revolutions_per_minute_t{*maxMotion.cruiseVelocity * gearRatio}.value(), slot);
  }
  if (maxMotion.allowedProfileError) {
    to.maxMotion.AllowedProfileError(maxMotion.allowedProfileError->value() * gearRatio, slot);
  }
}

void FillVelocitySlot(const ICSparkConfig::ClosedLoop::VelocitySlot& from,
  rev::spark::ClosedLoopConfig& to, ClosedLoopSlot slot, double gearRatio,
  wpi::units::volt_t voltageCompensation) {
  FillSharedSlotFields(from, wpi::units::revolutions_per_minute_t{1_tps * gearRatio}.value(),
    gearRatio, voltageCompensation, to, slot);
  if (from.iZone) {
    to.IZone(wpi::units::revolutions_per_minute_t{*from.iZone * gearRatio}.value(), slot);
  }
}

void FillClosedLoop(const ICSparkConfig::ClosedLoop& from, rev::spark::ClosedLoopConfig& to,
  double gearRatio, wpi::units::volt_t voltageCompensation) {
  FillPositionSlot(from.slot0, to, ClosedLoopSlot::kSlot0, gearRatio, voltageCompensation);
  FillVelocitySlot(from.slot1, to, ClosedLoopSlot::kSlot1, gearRatio, voltageCompensation);
  FillPositionSlot(from.slot2, to, ClosedLoopSlot::kSlot2, gearRatio, voltageCompensation);
  FillVelocitySlot(from.slot3, to, ClosedLoopSlot::kSlot3, gearRatio, voltageCompensation);

  if (from.positionWrappingEnabled) {
    to.PositionWrappingEnabled(*from.positionWrappingEnabled);
  }
  if (from.feedbackSensor && from.detachedEncoderDeviceId) {
    to.SetFeedbackSensor(*from.feedbackSensor, *from.detachedEncoderDeviceId);
  } else if (from.feedbackSensor) {
    to.SetFeedbackSensor(*from.feedbackSensor);
  }
}

void FillBase(const ICSparkConfig& from, rev::spark::SparkBaseConfig& to) {
  CheckConversion(from);
  const double gearRatio = from.gearRatio;
  const wpi::units::volt_t voltageCompensation = from.voltageCompensation;
  to.SetIdleMode(from.idleMode);
  if (from.inverted) {
    to.Inverted(*from.inverted);
  }
  if (from.smartCurrentLimit) {
    // REV takes whole amperes. Rounding down means the motor never exceeds the requested limit.
    to.SmartCurrentLimit(static_cast<int>(std::floor(from.smartCurrentLimit->stallLimit.value())),
      static_cast<int>(std::floor(from.smartCurrentLimit->freeLimit.value())),
      std::lround(from.smartCurrentLimit->limitRpm.value()));
  }
  if (from.secondaryCurrentLimit) {
    to.SecondaryCurrentLimit(
      from.secondaryCurrentLimit->limit.value(), from.secondaryCurrentLimit->chopCycles);
  }
  if (from.advanceCommutation) {
    to.AdvanceCommutation(from.advanceCommutation->value());
  }
  if (from.openLoopRampRate) {
    to.OpenLoopRampRate(from.openLoopRampRate->value());
  }
  if (from.closedLoopRampRate) {
    to.ClosedLoopRampRate(from.closedLoopRampRate->value());
  }
  to.VoltageCompensation(voltageCompensation.value());
  if (from.follow) {
    to.Follow(from.follow->leaderCanId, from.follow->invert);
  }

  const ICSparkConfig::AbsoluteEncoder& absolute = from.absoluteEncoder;
  if (absolute.inverted) {
    to.absoluteEncoder.Inverted(*absolute.inverted);
  }
  if (absolute.zeroOffset) {
    to.absoluteEncoder.ZeroOffset(absolute.zeroOffset->value());
  }
  if (absolute.averageDepth) {
    to.absoluteEncoder.AverageDepth(*absolute.averageDepth);
  }
  if (absolute.startPulseUs) {
    to.absoluteEncoder.StartPulseUs(*absolute.startPulseUs);
  }
  if (absolute.endPulseUs) {
    to.absoluteEncoder.EndPulseUs(*absolute.endPulseUs);
  }
  if (absolute.rangeOffset) {
    to.absoluteEncoder.RangeOffset(absolute.rangeOffset->value());
  }

  if (from.analogSensor.inverted) {
    to.analogSensor.Inverted(*from.analogSensor.inverted);
  }

  FillClosedLoop(from.closedLoop, to.closedLoop, gearRatio, voltageCompensation);

  const ICSparkConfig::Encoder& encoder = from.encoder;
  if (encoder.countsPerRevolution) {
    to.encoder.CountsPerRevolution(*encoder.countsPerRevolution);
  }
  if (encoder.inverted) {
    to.encoder.Inverted(*encoder.inverted);
  }
  if (encoder.quadratureAverageDepth) {
    to.encoder.QuadratureAverageDepth(*encoder.quadratureAverageDepth);
  }
  if (encoder.quadratureMeasurementPeriod) {
    to.encoder.QuadratureMeasurementPeriod(
      std::lround(encoder.quadratureMeasurementPeriod->value()));
  }

  const ICSparkConfig::LimitSwitch& limit = from.limitSwitch;
  if (limit.forwardLimitSwitchTriggerBehavior) {
    to.limitSwitch.ForwardLimitSwitchTriggerBehavior(*limit.forwardLimitSwitchTriggerBehavior);
  }
  if (limit.forwardLimitSwitchType) {
    to.limitSwitch.ForwardLimitSwitchType(*limit.forwardLimitSwitchType);
  }
  if (limit.forwardLimitSwitchPosition) {
    to.limitSwitch.ForwardLimitSwitchPosition(
      limit.forwardLimitSwitchPosition->value() * gearRatio);
  }
  if (limit.reverseLimitSwitchTriggerBehavior) {
    to.limitSwitch.ReverseLimitSwitchTriggerBehavior(*limit.reverseLimitSwitchTriggerBehavior);
  }
  if (limit.reverseLimitSwitchType) {
    to.limitSwitch.ReverseLimitSwitchType(*limit.reverseLimitSwitchType);
  }
  if (limit.reverseLimitSwitchPosition) {
    to.limitSwitch.ReverseLimitSwitchPosition(
      limit.reverseLimitSwitchPosition->value() * gearRatio);
  }
  if (limit.limitSwitchPositionSensor) {
    to.limitSwitch.LimitSwitchPositionSensor(*limit.limitSwitchPositionSensor);
  }

  const ICSparkConfig::Signals& signals = from.signals;
  if (signals.faultsPeriod) {
    to.signals.FaultsPeriodMs(std::lround(signals.faultsPeriod->value()));
  }
  if (signals.warningsPeriod) {
    to.signals.WarningsPeriodMs(std::lround(signals.warningsPeriod->value()));
  }
  if (signals.maxMotionSetpointPositionPeriod) {
    to.signals.MaxMotionSetpointPositionPeriodMs(
      std::lround(signals.maxMotionSetpointPositionPeriod->value()));
  }
  if (signals.maxMotionSetpointVelocityPeriod) {
    to.signals.MaxMotionSetpointVelocityPeriodMs(
      std::lround(signals.maxMotionSetpointVelocityPeriod->value()));
  }

  const ICSparkConfig::SoftLimit& soft = from.softLimit;
  if (soft.forwardSoftLimit) {
    to.softLimit.ForwardSoftLimit(soft.forwardSoftLimit->value() * gearRatio);
  }
  if (soft.forwardSoftLimitEnabled) {
    to.softLimit.ForwardSoftLimitEnabled(*soft.forwardSoftLimitEnabled);
  }
  if (soft.reverseSoftLimit) {
    to.softLimit.ReverseSoftLimit(soft.reverseSoftLimit->value() * gearRatio);
  }
  if (soft.reverseSoftLimitEnabled) {
    to.softLimit.ReverseSoftLimitEnabled(*soft.reverseSoftLimitEnabled);
  }
}

void FillAlternateEncoder(
  const ICSparkMaxConfig::AlternateEncoder& from, rev::spark::AlternateEncoderConfig& to) {
  if (from.countsPerRevolution) {
    to.CountsPerRevolution(*from.countsPerRevolution);
  }
  if (from.inverted) {
    to.Inverted(*from.inverted);
  }
  if (from.averageDepth) {
    to.AverageDepth(*from.averageDepth);
  }
  if (from.measurementPeriod) {
    to.MeasurementPeriod(std::lround(from.measurementPeriod->value()));
  }
}

void FillExternalEncoder(
  const ICSparkFlexConfig::ExternalEncoder& from, rev::spark::ExternalEncoderConfig& to) {
  if (from.countsPerRevolution) {
    to.CountsPerRevolution(*from.countsPerRevolution);
  }
  if (from.inverted) {
    to.Inverted(*from.inverted);
  }
  if (from.averageDepth) {
    to.AverageDepth(*from.averageDepth);
  }
  if (from.measurementPeriod) {
    to.MeasurementPeriod(std::lround(from.measurementPeriod->value()));
  }
}

// Fills the fields both slot types have.
void FillLoggedSharedSlotDefaults(auto& slot) {
  FillIfUnset(slot.p, 0.0);
  FillIfUnset(slot.i, 0.0);
  FillIfUnset(slot.d, 0.0);
  FillIfUnset(slot.feedForward.kS, 0.0);
  FillIfUnset(slot.feedForward.kV, 0.0);
  FillIfUnset(slot.feedForward.kA, 0.0);
  FillIfUnset(slot.maxMotion.maxAcceleration, wpi::units::turns_per_second_squared_t{0});
}

void FillLoggedSlotDefaults(ICSparkConfig::ClosedLoop::PositionSlot& slot) {
  FillLoggedSharedSlotDefaults(slot);
  // Skips kG and kCos. REV uses whichever of the two was written last, so writing a default for one
  // would switch off the other.
  FillIfUnset(slot.maxMotion.cruiseVelocity, 0_tps);
}

void FillLoggedSlotDefaults(ICSparkConfig::ClosedLoop::VelocitySlot& slot) {
  FillLoggedSharedSlotDefaults(slot);
}

}  // namespace

void CheckConversion(const ICSparkConfig& config) {
  if (!std::isfinite(config.gearRatio) || config.gearRatio <= 0.0) {
    throw std::invalid_argument("A Spark's gear ratio must be finite and positive");
  }
  if (!std::isfinite(config.voltageCompensation.value()) || config.voltageCompensation <= 0_V) {
    throw std::invalid_argument("A Spark's voltage compensation must be finite and positive");
  }
}

void FillIcDefaults(ICSparkConfig& config) {
  // The frames ICSpark::UpdateReport reads, at the 20 ms robot loop rate.
  constexpr wpi::units::millisecond_t DEFAULT_PERIOD{20};
  ICSparkConfig::Signals& signals = config.signals;
  FillIfUnset(signals.faultsPeriod, DEFAULT_PERIOD);
  FillIfUnset(signals.warningsPeriod, DEFAULT_PERIOD);
  FillIfUnset(signals.maxMotionSetpointPositionPeriod, DEFAULT_PERIOD);
  FillIfUnset(signals.maxMotionSetpointVelocityPeriod, DEFAULT_PERIOD);
}

void FillLoggedRevDefaults(ICSparkConfig& config) {
  FillIfUnset(config.inverted, false);
  FillIfUnset(config.smartCurrentLimit, {.stallLimit = 80_A,
                                          .freeLimit = 20_A,
                                          .limitRpm = wpi::units::revolutions_per_minute_t{10000}});

  FillLoggedSlotDefaults(config.closedLoop.slot0);
  FillLoggedSlotDefaults(config.closedLoop.slot1);
  FillLoggedSlotDefaults(config.closedLoop.slot2);
  FillLoggedSlotDefaults(config.closedLoop.slot3);

  ICSparkConfig::SoftLimit& softLimit = config.softLimit;
  FillIfUnset(softLimit.forwardSoftLimit, 0_tr);
  FillIfUnset(softLimit.forwardSoftLimitEnabled, false);
  FillIfUnset(softLimit.reverseSoftLimit, 0_tr);
  FillIfUnset(softLimit.reverseSoftLimitEnabled, false);
}

std::unique_ptr<rev::spark::SparkBaseConfig> MakeRevConfig(
  const ICSparkConfig& base, const SparkEncoderPort& encoderPort) {
  if (const auto* encoder = std::get_if<ICSparkMaxConfig::AlternateEncoder>(&encoderPort)) {
    auto revConfig = std::make_unique<rev::spark::SparkMaxConfig>();
    FillBase(base, *revConfig);
    FillAlternateEncoder(*encoder, revConfig->alternateEncoder);
    return revConfig;
  }
  auto revConfig = std::make_unique<rev::spark::SparkFlexConfig>();
  FillBase(base, *revConfig);
  FillExternalEncoder(
    std::get<ICSparkFlexConfig::ExternalEncoder>(encoderPort), revConfig->externalEncoder);
  return revConfig;
}

}  // namespace devices
