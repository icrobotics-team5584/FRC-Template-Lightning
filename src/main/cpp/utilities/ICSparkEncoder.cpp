#include "utilities/ICSparkEncoder.h"

#include "utilities/Dashboard.h"

#include <wpi/framework/RobotBase.hpp>

#include <utility>

ICSparkEncoder::ICSparkEncoder(rev::spark::SparkRelativeEncoder& inbuilt) : _inbuilt(inbuilt) {}

double ICSparkEncoder::GetPosition() const {
  switch (_selected) {
    case ABSOLUTE:
      return wpi::RobotBase::IsSimulation() ? _absoluteSimPos : _absolute->GetPosition().Get();
    case RELATIVE:
      return _relative->GetPosition().Get();
    case INBUILT:
    default:
      return _inbuilt.GetPosition().Get();
  }
}

double ICSparkEncoder::GetVelocity() const {
  switch (_selected) {
    case ABSOLUTE:
      return _absolute->GetVelocity().Get();
    case RELATIVE:
      return _relative->GetVelocity().Get();
    case INBUILT:
    default:
      return _inbuilt.GetVelocity().Get();
  }
}

void ICSparkEncoder::SetPosition(double pos) {
  if (_relative) {
    _relative->SetPosition(pos);
  }
  _inbuilt.SetPosition(pos);
  _absoluteSimPos = pos;  // Doesn't do anything for a real life absolute encoder
}

void ICSparkEncoder::UseAbsolute(rev::spark::SparkAbsoluteEncoder& encoder) {
  _selected = ABSOLUTE;
  _absolute = std::make_unique<rev::spark::SparkAbsoluteEncoder>(encoder);
}

void ICSparkEncoder::UseRelative(rev::spark::SparkFlexExternalEncoder& encoder) {
  _selected = RELATIVE;
  _relative = std::make_unique<rev::spark::SparkFlexExternalEncoder>(encoder);
}

void ICSparkEncoder::UseRelative(rev::spark::SparkMaxAlternateEncoder& encoder) {
  _selected = RELATIVE;
  _relative = std::make_unique<rev::spark::SparkMaxAlternateEncoder>(encoder);
}
