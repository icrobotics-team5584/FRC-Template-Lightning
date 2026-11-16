// The values a digital input reports every loop. A device reads hardware into one of these once
// each loop, so we only get one, known sensed value per robot loop.
#pragma once

namespace devices {

struct DigitalInputReport {
  // The level on the wire: true is high, false is low.
  bool value{false};

  // Lists every field with its name in the log file. See logging/ReportFields.h.
  static void ForEachField(auto& report, auto run) { run("value", report.value); }
};

}  // namespace devices
