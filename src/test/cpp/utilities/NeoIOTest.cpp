// Tests for the PRACTICE robot's NEO swerve module IO.
//
// CAN IDs here stay clear of the ones Constants.h gives the real robot.

#include "utilities/NeoIO.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "harness/Harness.h"

// The motors work in module and wheel turns, so the gear ratios must not be applied twice.
TEST_CASE("ReadsBackTheModuleAngleItWasGiven", "[NeoIO]") {
  NeoIO io{wpi::CANPort::CAN_S2, 57, 58, 59, 0_tr};
  harness::WaitForConfigWrites();

  io.SetAngle(0.25_tr);
  harness::RunFor(20_ms);

  CHECK_THAT(io.GetAngle().Degrees().value(), Catch::Matchers::WithinAbs(90.0, 0.5));
  CHECK_THAT(io.GetDrivenRotations().value(), Catch::Matchers::WithinAbs(0.0, 1e-6));
}
