// Minimal PNG writer (8-bit RGB, zlib), for the mission picture.
#ifndef SCOUT_MISSION__PNG_HPP_
#define SCOUT_MISSION__PNG_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace scout_mission
{

// rgb: width * height * 3 bytes, top row first. Throws std::runtime_error.
void writePng(const std::string & path, int width, int height, const std::vector<uint8_t> & rgb);

}  // namespace scout_mission

#endif  // SCOUT_MISSION__PNG_HPP_
