#include "utilities/ICSparkMax.h"

#include "Constants.h"

ICSparkMax::ICSparkMax(int deviceID, wpi::CANPort canPort)
  : SparkMax(canPort, deviceID, rev::spark::SparkLowLevel::MotorType::kBrushless),
    ICSpark(this, GetEncoder(), this->configAccessor) {}

void ICSparkMax::Set(double speed) {
  ICSpark::SetDutyCycle(speed);
}

void ICSparkMax::SetVoltage(wpi::units::volt_t output) {
  ICSpark::SetVoltage(output);
}

double ICSparkMax::Get() const {
  return ICSpark::GetDutyCycle();
}

void ICSparkMax::StopMotor() {
  ICSpark::StopMotor();
}

void ICSparkMax::UseAlternateEncoder() {
  ICSpark::UseRelativeEncoder(SparkMax::GetAlternateEncoder());
}