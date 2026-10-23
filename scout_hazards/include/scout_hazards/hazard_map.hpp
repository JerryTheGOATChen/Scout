// The hazard memory, without ROS: deduplicated hazard points plus the sonar
// evidence grid that decides when "the sonar sees something the lidar
// doesn't" has happened often enough to believe.
#ifndef SCOUT_HAZARDS__HAZARD_MAP_HPP_
#define SCOUT_HAZARDS__HAZARD_MAP_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "scout_hazards/hazard_types.hpp"

namespace scout_hazards
{

struct Hazard
{
  double x;
  double y;
  uint8_t type;
};

struct SonarEvidenceParams
{
  double cell{0.05};
  double hit{1.0};       // added per candidate return (scaled by beam weight)
  double miss{0.35};     // removed per return that passes through the cell
  double promote{3.0};   // evidence to become a hazard
  double demote{0.8};    // evidence below which a sonar hazard is dropped again
  double max{6.0};
};

class HazardMap
{
public:
  explicit HazardMap(double resolution = 0.025, SonarEvidenceParams sp = {});

  // Line-sensor hazards: permanent. Returns true if the cell was new.
  bool add(double x, double y, uint8_t type);
  // A line of points from (cx, cy) along (dx, dy) +- half_len, with `rows`
  // rows stepping along (nx, ny). Returns how many points were new.
  size_t addLine(
    double cx, double cy, double dx, double dy, double half_len, uint8_t type, int rows,
    double nx, double ny);

  // Sonar evidence. w scales the hit (beam center 1.0, edges less).
  void sonarHit(double x, double y, double w);
  void sonarMiss(double x, double y);
  // Promotes/demotes sonar cells; true if the sonar hazards changed.
  bool updateSonar();

  std::vector<Hazard> all() const;
  size_t count(uint8_t type) const;
  size_t size() const;
  void clear();

  std::string toYaml(const std::string & frame) const;
  // Replaces the contents; returns false on a parse error.
  bool fromYaml(const std::string & text, std::string * frame = nullptr);

private:
  static int64_t key(int ix, int iy) {return (static_cast<int64_t>(ix) << 32) ^ (iy & 0xffffffffLL);}
  int64_t cellKey(double x, double y, double res) const;

  double res_;
  SonarEvidenceParams sp_;
  std::vector<Hazard> fixed_;  // line-sensor hazards
  std::unordered_set<int64_t> fixed_keys_[HAZARD_TYPE_COUNT];
  std::unordered_map<int64_t, double> evidence_;
  std::unordered_set<int64_t> sonar_cells_;
};

}  // namespace scout_hazards

#endif  // SCOUT_HAZARDS__HAZARD_MAP_HPP_
