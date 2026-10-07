#include "utilities/ICMechanism2d.h"

void MechanismCircle2d::SetAngle(wpi::units::degree_t angle) {
  size_t spokes = _spokeLigaments.size();
  for (unsigned int i = 0; i < spokes; i++) {
    _spokeLigaments[i]->SetAngle(angle + (360_deg / spokes) * i);
  }
}

void MechanismCircle2d::SetIndicatorColor(const wpi::util::Color8Bit& color) {
  _spokeLigaments[0]->SetColor(color);
}

void MechanismCircle2d::SetCircleColor(const wpi::util::Color8Bit& color) {
  for (wpi::MechanismLigament2d* spoke : _spokeLigaments) {
    spoke->SetColor(color);
  }
}