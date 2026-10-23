#include "scout_mission/classify.hpp"

#include <algorithm>

#include "scout_interfaces/msg/base_state.hpp"
#include "scout_interfaces/msg/drop_event.hpp"

namespace scout_mission
{

using scout_interfaces::msg::BaseState;
using scout_interfaces::msg::DropEvent;

Classification classify(
  const std::array<uint8_t, 5> & ir_class, int n, const std::vector<bool> & prev_drop,
  const std::array<bool, 3> & prev_line, bool driving, bool jolt)
{
  Classification c;
  for (int i = 0; i < n; ++i) {
    c.drop.push_back(ir_class[i] == BaseState::IR_VOID || ir_class[i] == BaseState::IR_DARK);
  }
  for (int i = 0; i < 3; ++i) {c.line[i] = ir_class[i] == BaseState::IR_LINE;}
  bool new_drop = false, new_line = false;
  for (size_t i = 0; i < std::min(c.drop.size(), prev_drop.size()); ++i) {
    new_drop = new_drop || (c.drop[i] && !prev_drop[i]);
  }
  for (int i = 0; i < 3; ++i) {new_line = new_line || (c.line[i] && !prev_line[i]);}
  if (!new_drop && !new_line) {return c;}

  for (int i = 0; i < n; ++i) {c.sensors[i] = c.drop[i] || (i < 3 && c.line[i]);}
  const bool any_drop = std::any_of(c.drop.begin(), c.drop.end(), [](bool d) {return d;});
  const bool main_all = c.drop[0] && c.drop[1] && c.drop[2];  // the kit's three sensors
  if (main_all && (jolt || !driving)) {
    c.kind = DropEvent::LIFTED;
  } else if (any_drop) {
    bool void_seen = false;
    for (int i = 0; i < n; ++i) {void_seen = void_seen || ir_class[i] == BaseState::IR_VOID;}
    c.kind = void_seen ? DropEvent::CLIFF : DropEvent::BOUNDARY;
  } else {
    c.kind = DropEvent::TAPE;
  }
  return c;
}

}  // namespace scout_mission
