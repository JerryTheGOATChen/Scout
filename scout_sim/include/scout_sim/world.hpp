// 2D world for the simulator: what the lidar, sonar and line sensors can see.
//
// The point of the worlds is the things a 2D lidar misses:
//   walls, boxes     lidar + sonar see them, the robot hits them
//   glass            sonar sees it, the lidar looks straight through
//   mirrors          sonar echoes off the surface, the lidar's beam bounces and
//                    returns from whatever is reflected
//   low_obstacles    below the lidar's scan plane: sonar sees them, lidar doesn't
//   cliffs           holes in the floor (stairs down): only the line sensors notice
//   tape             dark tape on the floor: only the line sensors notice
#ifndef SCOUT_SIM__WORLD_HPP_
#define SCOUT_SIM__WORLD_HPP_

#include <array>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace scout_sim
{

struct Point
{
  double x, y;
  bool operator==(const Point & o) const {return x == o.x && y == o.y;}
};

struct Segment
{
  double x1, y1, x2, y2;
};

using Polygon = std::vector<Point>;

enum class Surface {Floor, Line, Void};

struct Tape
{
  std::vector<Point> points;
  double width;
};

struct Dock
{
  Point start, end;
  double width;
};

struct RayHit
{
  double range;  // inf: nothing within max_range
  int index;     // segment hit, -1 for none
};

Polygon boxPolygon(double cx, double cy, double length, double width, double yaw_deg = 0.0);
std::vector<Segment> polylineSegments(const std::vector<Point> & points, bool closed = false);
bool pointInPolygon(double x, double y, const Polygon & poly);
double distPointSegment(double px, double py, const Segment & s);
RayHit raycast(double ox, double oy, double angle, const std::vector<Segment> & segs,
  double max_range);
// Does any segment in a cross any in b?
bool segmentsIntersect(const std::vector<Segment> & a, const std::vector<Segment> & b);
// Inside a straight tape strip with square-cut ends.
bool onStrip(double px, double py, const Point & a, const Point & b, double width);

// Where a lidar beam ended up, after any bounces off mirrors.
struct LidarHit
{
  double range{std::numeric_limits<double>::infinity()};  // total path: what the lidar reports
  int index{-1};            // the surface it ended on, in lidar_segs
  double last_angle{0.0};   // the beam's direction on its last leg
  int bounces{0};
  double first_cos{0.0};    // on the first mirror: |cos| between beam and normal
  double first_mirror{0.0};  // the range of that mirror's surface
};

class World
{
public:
  explicit World(const std::string & path);

  // Lays the docking strip under the robot's start position: it ends 1 cm
  // past the line sensors and runs back under the car.
  void addDockTape(double sensor_x, double sensor_y, double yaw, double length = 0.55,
    double width = 0.048);

  Surface floorAt(double x, double y) const;
  double lidar(double ox, double oy, double angle, double max_range) const;
  LidarHit lidarRay(double ox, double oy, double angle, double max_range) const;
  // Shortest echo across the beam. Surfaces hit at a grazing angle reflect
  // the sound away (no echo), like a real HC-SR04.
  std::optional<double> sonar(double ox, double oy, double heading, double fov,
    double max_range = 4.0, double max_incidence_deg = 55.0) const;
  bool collides(const std::array<Point, 4> & footprint) const;
  bool overCliff(double x, double y) const;

  std::string name;
  std::array<double, 3> start;  // x, y, yaw (deg)
  std::vector<Segment> wall_segs, glass_segs, low_segs, mirror_segs;
  std::vector<Segment> lidar_segs, sonar_segs, solid_segs;
  std::vector<Polygon> box_polys, low_polys, cliffs;
  std::vector<Tape> tape;
  std::optional<Dock> dock;
};

}  // namespace scout_sim

#endif  // SCOUT_SIM__WORLD_HPP_
