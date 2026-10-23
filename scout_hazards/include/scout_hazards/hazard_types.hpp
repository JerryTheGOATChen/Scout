#ifndef SCOUT_HAZARDS__HAZARD_TYPES_HPP_
#define SCOUT_HAZARDS__HAZARD_TYPES_HPP_

#include <cstdint>

namespace scout_hazards
{

// The "type" field of /hazards/cloud.
enum HazardType : uint8_t
{
  HAZARD_CLIFF = 0,     // analog line sensors read VOID: a drop-off
  HAZARD_TAPE = 1,      // analog line sensors read LINE: a tape boundary
  HAZARD_BOUNDARY = 2,  // digital line sensors read DARK: drop-off or tape
  HAZARD_SONAR = 3,     // sonar saw something the lidar didn't: glass, low obstacle
  HAZARD_TYPE_COUNT = 4,
};

inline const char * hazardName(uint8_t t)
{
  switch (t) {
    case HAZARD_CLIFF: return "cliff";
    case HAZARD_TAPE: return "tape";
    case HAZARD_BOUNDARY: return "boundary";
    case HAZARD_SONAR: return "sonar";
    default: return "unknown";
  }
}

}  // namespace scout_hazards

#endif  // SCOUT_HAZARDS__HAZARD_TYPES_HPP_
