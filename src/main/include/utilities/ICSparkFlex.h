#pragma once

#include "utilities/ICSpark.h"

#include <wpi/hardware/bus/CANPort.hpp>

#include <rev/SparkFlex.h>

/**
 * Helper class to setup an ICSpark to control a Spark Flex. See ICSpark for
 * further details.
 */
class ICSparkFlex : public rev::spark::SparkFlex, public ICSpark {
 public:
  ICSparkFlex(int deviceID, wpi::CANPort canPort);

  static constexpr int VORTEX_ENCODER_RESOLUTION = 7168;

  /**
   * Stop the motor until Set is called again or closed loop control is started.
   */
  void StopMotor();

  /**
   * Sets the duty cycle of a speed controller.
   *
   * @param speed The duty cycle to set. Value should be between -1.0 and 1.0.
   */
  void Set(double speed);

  /**
   * Sets the voltage of a speed controller.
   *
   * @param output The voltage to set.
   */
  void SetVoltage(wpi::units::volt_t output) override;

  /**
   * Common interface for getting the current set speed of a speed controller.
   *
   * @return The current set speed.  Value is between -1.0 and 1.0.
   */
  double Get() const;

  /**
   * Use an external quadrature (relative) encoder connected to the Spark Flex
   * as the feedback device. This will be used for dashboard displays and PID
   * feedback.
   */
  void UseExternalEncoder();
};