#include "devices/MotorIntent.h"

#include <wpi/telemetry/TelemetryTable.hpp>

namespace devices {

void MotorIntent::LogTo(wpi::telemetry::TelemetryTable& table) const {
  // Telemetry has no way to log an enum, so these log as their number.
  table.Log("controlType", static_cast<int>(controlType));
  table.Log("outputType", static_cast<int>(outputType));
  table.Log("voltage", voltage);
  table.Log("dutyCycle", dutyCycle);
  table.Log("current", current);
  table.Log("positionTarget", positionTarget);
  table.Log("velocityTarget", velocityTarget);
  table.Log("slot", slot);
  table.Log("arbFeedForwardVolts", arbFeedForwardVolts);
  table.Log("arbFeedForwardDutyCycle", arbFeedForwardDutyCycle);
}

}  // namespace devices
