#include "utilities/ICSparkFlex.h"

#include "Constants.h"

ICSparkFlex::ICSparkFlex(int deviceID, wpi::CANPort canPort)
  : SparkFlex(canPort, deviceID, rev::spark::SparkLowLevel::MotorType::kBrushless),
    ICSpark(this, GetEncoder(), this->configAccessor) {}

void ICSparkFlex::Set(double speed) {
  ICSpark::SetDutyCycle(speed);
}

void ICSparkFlex::SetVoltage(wpi::units::volt_t output) {
  ICSpark::SetVoltage(output);
}

double ICSparkFlex::Get() const {
  return ICSpark::GetDutyCycle();
}

void ICSparkFlex::StopMotor() {
  ICSpark::StopMotor();
}

void ICSparkFlex::UseExternalEncoder() {
  ICSpark::UseRelativeEncoder(SparkFlex::GetExternalEncoder());
}