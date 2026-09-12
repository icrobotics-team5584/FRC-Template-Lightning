#include "subsystems/SubArm.h"
#include "subsystems/SubElevator.h"

#include <gtest/gtest.h>

TEST(GenericSubsystems, ElevatorTargetsAreClampedForBothCommandOverloads) {
  auto& elevator = SubElevator::GetInstance();

  for (auto requestedHeight : {-1_m, 0.6_m, 10_m}) {
    auto fixedTarget = elevator.CmdElevatorToPosition(requestedHeight);
    fixedTarget.get()->Initialize();
    fixedTarget.get()->End(false);
    auto actualTarget = elevator.GetTargetHeight();

    int calls = 0;
    auto suppliedTarget = elevator.CmdElevatorToPosition([&] {
      ++calls;
      return requestedHeight;
    });
    EXPECT_EQ(calls, 0);
    suppliedTarget.get()->Initialize();
    suppliedTarget.get()->End(false);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(elevator.GetTargetHeight(), actualTarget);

    if (requestedHeight < 0_m) {
      EXPECT_EQ(actualTarget, 0_m);
    } else if (requestedHeight > 2_m) {
      EXPECT_EQ(actualTarget, 1.54_m);
    } else {
      EXPECT_EQ(actualTarget, requestedHeight);
    }
  }
}

TEST(GenericSubsystems, ElevatorStopRequiresItsSubsystem) {
  auto& elevator = SubElevator::GetInstance();
  auto stop = elevator.ElevatorStop();
  EXPECT_EQ(stop.get()->GetRequirements().count(&elevator), 1u);
}

TEST(GenericSubsystems, ArmRejectsPositionCommandsBeforeLocalising) {
  auto& arm = SubArm::GetInstance();
  ASSERT_FALSE(arm.HasLocalised());
  auto startingTarget = arm.GetTargetPosition();
  auto move = arm.SetPosition(90_deg);
  move.get()->Initialize();
  move.get()->End(false);
  EXPECT_EQ(arm.GetTargetPosition(), startingTarget);
}
