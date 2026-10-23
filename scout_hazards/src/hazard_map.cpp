#include "scout_hazards/hazard_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace scout_hazards
{

HazardMap::HazardMap(double resolution, SonarEvidenceParams sp)
: res_(resolution), sp_(sp) {}

int64_t HazardMap::cellKey(double x, double y, double res) const
{
  return key(static_cast<int>(std::floor(x / res)), static_cast<int>(std::floor(y / res)));
}

bool HazardMap::add(double x, double y, uint8_t type)
{
  if (type >= HAZARD_TYPE_COUNT || type == HAZARD_SONAR) {return false;}
  const int64_t k = cellKey(x, y, res_);
  if (!fixed_keys_[type].insert(k).second) {return false;}
  // store the cell center so saved maps don't depend on where in the cell it landed
  const double cx = (std::floor(x / res_) + 0.5) * res_;
  const double cy = (std::floor(y / res_) + 0.5) * res_;
  fixed_.push_back({cx, cy, type});
  return true;
}

size_t HazardMap::addLine(
  double cx, double cy, double dx, double dy, double half_len, uint8_t type, int rows,
  double nx, double ny)
{
  size_t added = 0;
  const double step = res_ * 0.8;
  const int n = static_cast<int>(std::ceil(half_len / step));
  for (int r = 0; r < std::max(1, rows); ++r) {
    // the 1e-4 keeps rows off exact cell boundaries, where rounding merges them
    const double off = r * res_ + 1e-4;
    const double ox = cx + off * nx, oy = cy + off * ny;
    for (int i = -n; i <= n; ++i) {
      const double t = std::max(-half_len, std::min(half_len, i * step));
      if (add(ox + t * dx, oy + t * dy, type)) {++added;}
    }
  }
  return added;
}

void HazardMap::sonarHit(double x, double y, double w)
{
  double & e = evidence_[cellKey(x, y, sp_.cell)];
  e = std::min(sp_.max, e + sp_.hit * w);
}

void HazardMap::sonarMiss(double x, double y)
{
  auto it = evidence_.find(cellKey(x, y, sp_.cell));
  if (it == evidence_.end()) {return;}
  it->second -= sp_.miss;
  if (it->second <= 0.0) {
    it->second = 0.0;
  }
}

bool HazardMap::updateSonar()
{
  bool changed = false;
  for (auto it = evidence_.begin(); it != evidence_.end(); ) {
    const bool is_hazard = sonar_cells_.count(it->first) > 0;
    if (!is_hazard && it->second >= sp_.promote) {
      sonar_cells_.insert(it->first);
      changed = true;
    } else if (is_hazard && it->second < sp_.demote) {
      sonar_cells_.erase(it->first);
      changed = true;
    }
    if (it->second <= 0.0 && !sonar_cells_.count(it->first)) {
      it = evidence_.erase(it);
    } else {
      ++it;
    }
  }
  return changed;
}

std::vector<Hazard> HazardMap::all() const
{
  std::vector<Hazard> out = fixed_;
  for (int64_t k : sonar_cells_) {
    const int ix = static_cast<int>(k >> 32);
    const int iy = static_cast<int>(static_cast<int32_t>(k & 0xffffffffLL));
    out.push_back({(ix + 0.5) * sp_.cell, (iy + 0.5) * sp_.cell, HAZARD_SONAR});
  }
  return out;
}

size_t HazardMap::count(uint8_t type) const
{
  if (type == HAZARD_SONAR) {return sonar_cells_.size();}
  return type < HAZARD_TYPE_COUNT ? fixed_keys_[type].size() : 0;
}

size_t HazardMap::size() const {return fixed_.size() + sonar_cells_.size();}

void HazardMap::clear()
{
  fixed_.clear();
  for (auto & s : fixed_keys_) {s.clear();}
  evidence_.clear();
  sonar_cells_.clear();
}

std::string HazardMap::toYaml(const std::string & frame) const
{
  std::ostringstream o;
  o << "# scout hazard map: x, y, type (0 cliff, 1 tape, 2 boundary, 3 sonar)\n";
  o << "frame: " << frame << "\n";
  o << "resolution: " << res_ << "\n";
  o << "counts: {cliff: " << count(HAZARD_CLIFF) << ", tape: " << count(HAZARD_TAPE)
    << ", boundary: " << count(HAZARD_BOUNDARY) << ", sonar: " << count(HAZARD_SONAR) << "}\n";
  o << "hazards:\n";
  char buf[64];
  for (const auto & h : all()) {
    std::snprintf(buf, sizeof(buf), "  - [%.3f, %.3f, %d]\n", h.x, h.y, h.type);
    o << buf;
  }
  return o.str();
}

bool HazardMap::fromYaml(const std::string & text, std::string * frame)
{
  HazardMap loaded(res_, sp_);
  std::istringstream in(text);
  std::string line;
  bool in_list = false;
  while (std::getline(in, line)) {
    const auto first = line.find_first_not_of(' ');
    if (first == std::string::npos || line[first] == '#') {continue;}
    if (line.compare(first, 6, "frame:") == 0 && frame) {
      std::string f = line.substr(first + 6);
      f.erase(0, f.find_first_not_of(' '));
      *frame = f;
    } else if (line.compare(first, 8, "hazards:") == 0) {
      in_list = true;
    } else if (in_list && line[first] == '-') {
      double x, y;
      int t;
      if (std::sscanf(line.c_str() + first, "- [%lf , %lf , %d]", &x, &y, &t) != 3) {
        return false;
      }
      if (t == HAZARD_SONAR) {
        loaded.evidence_[loaded.cellKey(x, y, sp_.cell)] = sp_.max;
        loaded.sonar_cells_.insert(loaded.cellKey(x, y, sp_.cell));
      } else {
        loaded.add(x, y, static_cast<uint8_t>(t));
      }
    }
  }
  *this = loaded;
  return true;
}

}  // namespace scout_hazards
