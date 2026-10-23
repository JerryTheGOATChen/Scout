// What the line sensors just saw: the safety supervisor's decision, as a pure
// function so it can be unit tested.
#ifndef SCOUT_MISSION__CLASSIFY_HPP_
#define SCOUT_MISSION__CLASSIFY_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace scout_mission
{

struct Classification
{
  std::vector<bool> drop;          // per fitted sensor: VOID or DARK
  std::array<bool, 3> line{};      // the kit's three sensors: LINE
  std::optional<uint8_t> kind;     // DropEvent kind, when something new appeared
  std::array<bool, 5> sensors{};   // which sensors triggered (BaseState order)
};

// ir_class: per-sensor classes (BaseState order); n: sensors fitted (3 or 5);
// prev_*: the last sample's drop / line; driving: forward PWM was applied
// just before; jolt: an IMU felt a bump recently (always false without one).
Classification classify(
  const std::array<uint8_t, 5> & ir_class, int n, const std::vector<bool> & prev_drop,
  const std::array<bool, 3> & prev_line, bool driving, bool jolt);

}  // namespace scout_mission

#endif  // SCOUT_MISSION__CLASSIFY_HPP_
