#include "scout_sim/world.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace scout_sim
{

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();

std::vector<Point> points(const YAML::Node & n)
{
  std::vector<Point> out;
  for (const auto & p : n) {out.push_back({p[0].as<double>(), p[1].as<double>()});}
  return out;
}

}  // namespace

Polygon boxPolygon(double cx, double cy, double length, double width, double yaw_deg)
{
  const double c = std::cos(yaw_deg * M_PI / 180.0), s = std::sin(yaw_deg * M_PI / 180.0);
  const double hl = length / 2, hw = width / 2;
  Polygon out;
  for (const auto & [x, y] : {Point{hl, hw}, Point{-hl, hw}, Point{-hl, -hw}, Point{hl, -hw}}) {
    out.push_back({cx + c * x - s * y, cy + s * x + c * y});
  }
  return out;
}

std::vector<Segment> polylineSegments(const std::vector<Point> & pts_in, bool closed)
{
  std::vector<Point> pts = pts_in;
  if (closed && !pts.empty() && !(pts.front() == pts.back())) {pts.push_back(pts.front());}
  std::vector<Segment> out;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    out.push_back({pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y});
  }
  return out;
}

bool pointInPolygon(double x, double y, const Polygon & poly)
{
  bool inside = false;
  const size_t n = poly.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = poly[i].x, yi = poly[i].y, xj = poly[j].x, yj = poly[j].y;
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {inside = !inside;}
  }
  return inside;
}

double distPointSegment(double px, double py, const Segment & s)
{
  const double dx = s.x2 - s.x1, dy = s.y2 - s.y1;
  const double l2 = dx * dx + dy * dy;
  const double t = l2 == 0.0 ? 0.0 :
    std::clamp(((px - s.x1) * dx + (py - s.y1) * dy) / l2, 0.0, 1.0);
  return std::hypot(px - (s.x1 + t * dx), py - (s.y1 + t * dy));
}

RayHit raycast(double ox, double oy, double angle, const std::vector<Segment> & segs,
  double max_range)
{
  const double dx = std::cos(angle), dy = std::sin(angle);
  RayHit best{kInf, -1};
  for (size_t k = 0; k < segs.size(); ++k) {
    const Segment & s = segs[k];
    const double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
    const double denom = dx * ey - dy * ex;
    if (std::abs(denom) <= 1e-12) {continue;}
    const double ax = s.x1 - ox, ay = s.y1 - oy;
    const double t = (ax * ey - ay * ex) / denom;  // along the ray
    const double u = (ax * dy - ay * dx) / denom;  // along the segment
    if (t > 1e-6 && u >= 0.0 && u <= 1.0 && t <= max_range && t < best.range) {
      best = {t, static_cast<int>(k)};
    }
  }
  return best;
}

bool segmentsIntersect(const std::vector<Segment> & a, const std::vector<Segment> & b)
{
  for (const auto & p : a) {
    const double rx = p.x2 - p.x1, ry = p.y2 - p.y1;
    for (const auto & q : b) {
      const double sx = q.x2 - q.x1, sy = q.y2 - q.y1;
      const double rxs = rx * sy - ry * sx;
      if (std::abs(rxs) <= 1e-12) {continue;}
      const double qpx = q.x1 - p.x1, qpy = q.y1 - p.y1;
      const double t = (qpx * sy - qpy * sx) / rxs;
      const double u = (qpx * ry - qpy * rx) / rxs;
      if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {return true;}
    }
  }
  return false;
}

bool onStrip(double px, double py, const Point & a, const Point & b, double width)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double len = std::hypot(dx, dy);
  if (len == 0.0) {return false;}
  const double t = ((px - a.x) * dx + (py - a.y) * dy) / len;  // along, meters
  const double n = std::abs((px - a.x) * dy - (py - a.y) * dx) / len;  // across
  return t >= 0.0 && t <= len && n <= width / 2;
}

World::World(const std::string & path)
{
  YAML::Node d;
  try {
    d = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot load world " + path + ": " + e.what());
  }
  name = d["name"] ? d["name"].as<std::string>() : "world";
  for (int i = 0; i < 3; ++i) {start[i] = d["start"][i].as<double>();}
  std::vector<Segment> walls;
  for (const auto & pl : d["walls"]) {
    const auto s = polylineSegments(points(pl));
    walls.insert(walls.end(), s.begin(), s.end());
  }
  for (const auto & b : d["boxes"]) {
    box_polys.push_back(boxPolygon(b[0].as<double>(), b[1].as<double>(), b[2].as<double>(),
      b[3].as<double>(), b.size() > 4 ? b[4].as<double>() : 0.0));
    const auto s = polylineSegments(box_polys.back(), true);
    walls.insert(walls.end(), s.begin(), s.end());
  }
  wall_segs = walls;
  for (const auto & pl : d["glass"]) {
    const auto s = polylineSegments(points(pl));
    glass_segs.insert(glass_segs.end(), s.begin(), s.end());
  }
  for (const auto & pl : d["mirrors"]) {
    const auto s = polylineSegments(points(pl));
    mirror_segs.insert(mirror_segs.end(), s.begin(), s.end());
  }
  for (const auto & poly : d["low_obstacles"]) {
    low_polys.push_back(points(poly));
    const auto s = polylineSegments(low_polys.back(), true);
    low_segs.insert(low_segs.end(), s.begin(), s.end());
  }
  for (const auto & poly : d["cliffs"]) {cliffs.push_back(points(poly));}
  for (const auto & t : d["tape"]) {
    tape.push_back({points(t["points"]), t["width"] ? t["width"].as<double>() : 0.048});
  }
  lidar_segs = wall_segs;
  sonar_segs = wall_segs;
  sonar_segs.insert(sonar_segs.end(), glass_segs.begin(), glass_segs.end());
  sonar_segs.insert(sonar_segs.end(), low_segs.begin(), low_segs.end());
  sonar_segs.insert(sonar_segs.end(), mirror_segs.begin(), mirror_segs.end());
  solid_segs = sonar_segs;
}

void World::addDockTape(double sensor_x, double sensor_y, double yaw, double length, double width)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const Point end{sensor_x + 0.01 * c, sensor_y + 0.01 * s};
  const Point begin{end.x - length * c, end.y - length * s};
  tape.push_back({{begin, end}, width});
  dock = Dock{begin, end, width};
}

Surface World::floorAt(double x, double y) const
{
  for (const auto & poly : cliffs) {
    if (pointInPolygon(x, y, poly)) {return Surface::Void;}
  }
  for (const auto & t : tape) {
    for (size_t i = 0; i + 1 < t.points.size(); ++i) {
      if (onStrip(x, y, t.points[i], t.points[i + 1], t.width)) {return Surface::Line;}
    }
  }
  return Surface::Floor;
}

double World::lidar(double ox, double oy, double angle, double max_range) const
{
  return lidarRay(ox, oy, angle, max_range).range;
}

LidarHit World::lidarRay(double ox, double oy, double angle, double max_range) const
{
  LidarHit out;
  double travelled = 0.0;
  for (int leg = 0; leg < 3; ++leg) {
    const double left = max_range - travelled;
    const RayHit wall = raycast(ox, oy, angle, lidar_segs, left);
    const RayHit mirror = raycast(ox, oy, angle, mirror_segs, left);
    out.last_angle = angle;
    if (mirror.index < 0 || mirror.range >= wall.range) {
      if (wall.index >= 0) {
        out.range = travelled + wall.range;
        out.index = wall.index;
      }
      return out;
    }
    const Segment & m = mirror_segs[mirror.index];
    const double seg_angle = std::atan2(m.y2 - m.y1, m.x2 - m.x1);
    if (out.bounces == 0) {
      out.first_cos = std::abs(std::sin(angle - seg_angle));
      out.first_mirror = mirror.range;
    }
    ++out.bounces;
    travelled += mirror.range;
    ox += mirror.range * std::cos(angle);
    oy += mirror.range * std::sin(angle);
    angle = 2.0 * seg_angle - angle;
    // step off the glass so the next leg doesn't hit it again
    ox += 1e-6 * std::cos(angle);
    oy += 1e-6 * std::sin(angle);
  }
  return out;  // lost between facing mirrors: no return
}

std::optional<double> World::sonar(double ox, double oy, double heading, double fov,
  double max_range, double max_incidence_deg) const
{
  std::optional<double> best;
  const double cos_lim = std::cos(max_incidence_deg * M_PI / 180.0);
  for (int k = 0; k < 7; ++k) {
    const double a = heading - fov / 2 + fov * k / 6.0;
    const RayHit hit = raycast(ox, oy, a, sonar_segs, max_range);
    if (hit.index < 0) {continue;}
    const Segment & s = sonar_segs[hit.index];
    const double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
    // |cos| between the ray and the surface normal
    const double c = std::abs(std::cos(a) * ey - std::sin(a) * ex) / std::hypot(ex, ey);
    if (c >= cos_lim && (!best || hit.range < *best)) {best = hit.range;}
  }
  return best;
}

bool World::collides(const std::array<Point, 4> & fp) const
{
  std::vector<Segment> edges;
  for (size_t i = 0; i < 4; ++i) {
    const Point & a = fp[i];
    const Point & b = fp[(i + 1) % 4];
    edges.push_back({a.x, a.y, b.x, b.y});
  }
  if (segmentsIntersect(edges, solid_segs)) {return true;}
  // an obstacle entirely inside the footprint (small box)
  const Polygon fp_poly(fp.begin(), fp.end());
  for (const auto * polys : {&low_polys, &box_polys}) {
    for (const auto & poly : *polys) {
      if (pointInPolygon(poly[0].x, poly[0].y, fp_poly)) {return true;}
    }
  }
  return false;
}

bool World::overCliff(double x, double y) const
{
  return std::any_of(cliffs.begin(), cliffs.end(), [&](const Polygon & p) {
             return pointInPolygon(x, y, p);
           });
}

}  // namespace scout_sim
