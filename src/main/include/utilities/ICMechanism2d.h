#pragma once

#include <wpi/smartdashboard/Mechanism2d.hpp>
#include <wpi/smartdashboard/MechanismLigament2d.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/util/Color8Bit.hpp>

#include <string_view>

class MechanismCircle2d {
 public:
  template <typename T>
    requires std::same_as<T*, wpi::MechanismRoot2d*> ||
             std::convertible_to<T*, wpi::MechanismObject2d*>
  MechanismCircle2d(T* location, const std::string& name, double radius, wpi::units::degree_t angle,
    int spokes = 3, double spokeWidth = 6.0,
    const wpi::util::Color8Bit& indicatorColor = {51, 149, 234}, /* #3395ea */
    const wpi::util::Color8Bit& spokeColor = {255, 255, 255}     /* #ffffff */
  ) {
    // Create circle background spokes
    for (int i = 0; i < spokes; i++) {
      /* If it's the first spoke, set its color to indicatorColor */
      const wpi::util::Color8Bit& color = i == 0 ? indicatorColor : spokeColor;
      wpi::MechanismLigament2d* spoke = location->template Append<wpi::MechanismLigament2d>(
        name + "_spoke" + std::to_string(i), radius, angle + (360_deg / spokes) * i, spokeWidth,
        color);  // append spoke ligament to chosen location
      _spokeLigaments.push_back(spoke);
    }
  }

  void SetAngle(wpi::units::degree_t angle);
  void SetCircleColor(const wpi::util::Color8Bit& color);
  void SetIndicatorColor(const wpi::util::Color8Bit& color);

 private:
  std::vector<wpi::MechanismLigament2d*> _spokeLigaments;
};