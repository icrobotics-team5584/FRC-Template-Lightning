// Puts tunables under one dashboard path, so each one only needs a short name.
#pragma once

#include <wpi/tunables/Tunables.hpp>
// Lets unit types like meters_per_second_t be tunables.
#include <wpi/units/tunable.hpp>

#include <string_view>

class ICTunableTable {
 public:
  // Makes a table at path, eg "Drivebase/tunable".
  explicit ICTunableTable(std::string_view path) : _table{wpi::tunables::GetTable(path)} {}

  /**
   * Puts a value on the dashboard under this table's path, where it can be changed while the robot
   * runs. The table must be declared above any class member that uses it.
   *
   * @param name Name shown on the dashboard, eg "maxVelocity".
   * @param defaultValue Starting value. Its type sets the tunable's type, so write 1.0 (not 1)
   * for a double.
   */
  template <typename T>
  wpi::tunables::Tunable<T> Add(std::string_view name, T defaultValue) {
    wpi::tunables::Tunable<T> tunable{defaultValue};
    _table.Publish(name, tunable);
    return tunable;
  }

 private:
  wpi::tunables::TunableTable _table;
};
