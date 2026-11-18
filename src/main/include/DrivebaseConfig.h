#pragma once

#include "utilities/BotVars.h"

#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>

namespace drivebaseConfig {
// Drive controls
constexpr wpi::units::meters_per_second_t MAX_VELOCITY = 4_mps;
constexpr wpi::units::turns_per_second_t MAX_TELEOP_ANGULAR_VELOCITY = 300_deg_per_s;

constexpr wpi::units::meters_per_second_t MAX_P2P_VELOCITY = 4_mps;
constexpr wpi::units::meters_per_second_squared_t MAX_P2P_ACCEL = 15_mps_sq;
constexpr wpi::units::turns_per_second_t MAX_P2P_ANGULAR_VELOCITY = 300_deg_per_s;
constexpr wpi::units::turns_per_second_squared_t MAX_P2P_ANGULAR_ACCEL = 6_tr_per_s_sq;

constexpr double MAX_JOYSTICK_ACCEL = 5;
constexpr double MAX_ANGULAR_JOYSTICK_ACCEL = 3;
constexpr double JOYSTICK_DEADBAND = 0.08;
constexpr double TRANSLATION_EXPONENT = 2;  // Set to 1 for linear scaling
constexpr double ROTATION_EXPONENT = 1;     // Set to 1 for linear scaling

// Swerve config
constexpr wpi::math::Translation2d FL_POSITION{+0.281_m, +0.281_m};
constexpr wpi::math::Translation2d FR_POSITION{+0.281_m, -0.281_m};
constexpr wpi::math::Translation2d BL_POSITION{-0.281_m, +0.281_m};
constexpr wpi::math::Translation2d BR_POSITION{-0.281_m, -0.281_m};

const wpi::units::turn_t FRONT_RIGHT_MAG_OFFSET = 0_tr;
const wpi::units::turn_t FRONT_LEFT_MAG_OFFSET = 0_tr;
const wpi::units::turn_t BACK_RIGHT_MAG_OFFSET = 0_tr;
const wpi::units::turn_t BACK_LEFT_MAG_OFFSET = 0_tr;

// PID constants for translation and rotation controllers
/* We use std::array<T, int> instead of wpi::math::PIDController to avoid the
 * static initialization order fiasco. i.e. wpi::math::PIDController gets
 * incorrectly deconstructed and causes a segfaualt when exiting the sim.*/
constexpr std::array<double, 3> P2P_TRANSLATION_PID{5, 0, 0};
constexpr std::array<double, 3> P2P_ROTATION_PID{26, 0, 0};

static constexpr wpi::units::meter_t CENTRE_TO_BUMPER_EDGE = 0.435_m;
}  // namespace drivebaseConfig