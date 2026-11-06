// Finds mirrors by fusing the sonar and the lidar. No ROS in here, so it is
// unit-tested on made-up rooms (test/test_mirror_tracker.cpp).
//
// A lidar beam bounces off a mirror and returns from whatever is reflected, so
// the lidar sees a fake room behind the glass. Sound echoes off the surface.
//
//   MirrorEkf      where the mirror's plane is: an EKF on the line
//                  x cos(alpha) + y sin(alpha) = rho. Sonar echoes measure the
//                  range to it; lidar points on it (its frame, the wall it
//                  hangs on) measure it directly; and each lidar point seen
//                  through it, paired with the real point it is a reflection
//                  of, measures it exactly: the mirror is their perpendicular
//                  bisector.
//   MirrorTracker  which surfaces are mirrors: starts a plane where the sonar
//                  echoes short of the lidar, then uses the lidar to measure its
//                  width and to tell a mirror from glass or a low box: points
//                  seen through a mirror, reflected back across its plane, land
//                  on real things in the room.
#ifndef SCOUT_HAZARDS__MIRROR_TRACKER_HPP_
#define SCOUT_HAZARDS__MIRROR_TRACKER_HPP_

#include <Eigen/Dense>

#include <cstdint>
#include <deque>
#include <unordered_map>
#include <map>
#include <optional>
#include <vector>

namespace scout_hazards
{

class MirrorEkf
{
public:
  enum class Update {Used, NoEcho, Gated};

  MirrorEkf(double rho, double alpha, double rho_std, double alpha_std);

  // The range a sonar at origin pointing along yaw should read and its Jacobian
  // with respect to (rho, alpha). Empty if the plane is too steep to echo.
  std::optional<double> expectedEcho(
    const Eigen::Vector2d & origin, double yaw, double half_fov, double max_incidence,
    Eigen::RowVector2d * jacobian = nullptr) const;

  Update updateEcho(
    const Eigen::Vector2d & origin, double yaw, double half_fov, double range, double var,
    double max_incidence, double gate_chi2);
  // A lidar point that lies on the plane.
  Update updatePoint(const Eigen::Vector2d & point, double var, double gate_chi2);
  // The map shifts a little as SLAM corrects itself: keeps the plane able to follow.
  void addProcessNoise(double rho_var, double alpha_var);
  // Starts over from a better guess (the lidar's search found one).
  void reset(double rho, double alpha, double rho_std, double alpha_std);
  // A point seen through the mirror and the real point it reflects. point_var:
  // each point's position variance.
  Update updateReflection(
    const Eigen::Vector2d & phantom, const Eigen::Vector2d & real, double point_var,
    double gate_chi2);

  Eigen::Vector2d normal() const {return {std::cos(alpha_), std::sin(alpha_)};}
  Eigen::Vector2d tangent() const {return {-std::sin(alpha_), std::cos(alpha_)};}
  double rho() const {return rho_;}
  double alpha() const {return alpha_;}
  const Eigen::Matrix2d & covariance() const {return P_;}

private:
  void correct(const Eigen::RowVector2d & H, double innovation, double S, double var);
  void correct2(const Eigen::Matrix2d & H, const Eigen::Vector2d & innovation,
    const Eigen::Matrix2d & R);

  double rho_, alpha_;
  Eigen::Matrix2d P_;
};

// Points on a grid, for "is anything within r of here?"
class PointGrid
{
public:
  explicit PointGrid(double cell);
  void add(const Eigen::Vector2d & p);
  bool near(const Eigen::Vector2d & q, double r) const;

private:
  static int64_t pack(int ix, int iy);
  int64_t key(const Eigen::Vector2d & p) const;
  double cell_;
  std::unordered_map<int64_t, std::vector<Eigen::Vector2d>> cells_;
};

// One lidar scan in the map frame.
struct WorldScan
{
  Eigen::Vector2d origin{Eigen::Vector2d::Zero()};
  std::vector<double> angles;  // beam directions
  std::vector<double> ranges;  // +inf: no return
};

struct MirrorParams
{
  // sonar
  double echo_std{0.03};          // m, echo noise plus the robot's pose error
  double max_incidence{0.96};     // rad, 55 deg: steeper surfaces reflect the sound away
  double gate_chi2{6.63};
  double min_echo{0.10};
  double max_echo{1.9};           // base_bridge reports nothing past 2 m
  double agree_margin{0.15};      // the lidar this far past an echo disagrees with it
  double cone_margin{0.07};       // rad, added to the cone when comparing with the lidar
  // starting a plane
  int seed_echoes{6};             // disagreeing echoes close together...
  double seed_radius{0.5};
  double seed_max_std{0.04};      // ...this straight, across the fitted line...
  double seed_min_spread{0.05};   // ...and spread along it (std): one spot is no line
  size_t max_candidates{40};
  double seed_rho_std{0.05};
  double seed_alpha_std{0.26};
  // lidar against a plane
  double point_std{0.02};
  double on_plane{0.04};          // a return this close to the plane is on it
  double through{0.10};           // a return this far past the plane went through it
  double min_cos{0.2};            // beams closer to parallel than this are ignored
  double bin_size{0.05};
  int bin_min_through{3};         // through-beams before a stretch of plane counts...
  double bin_min_share{0.3};      // ...and their share (the mirror's ends share a bin with wall)
  double search_margin{0.5};      // how far past the known width to look
  // An echo joins a plane only this close to where that plane has echoed
  // before: a mirror is a segment, not the infinite line through it.
  double echo_margin{0.3};
  // reflected points landing on the real room
  int reflect_decimate{4};
  double reflect_match{0.08};     // counts as a match (mirror or not)
  // Only points this far behind the plane are tested: one just behind it
  // reflects to just in front of it, usually onto the same object. A mirror's
  // fake room is deep.
  double reflect_min_depth{0.4};
  // A wall running across the plane is its own reflection; the lidar sees it
  // at the pair's midpoint. On the candidate glass a mirror shows nothing
  // there, so such pairs prove nothing. (Beside the glass, on the wall a mirror
  // hangs on, the lidar does see something: that's fine.)
  double midpoint_clear{0.05};
  double pair_gate_max{0.30};     // pairs used to refine the plane, while it's uncertain
  int max_pairs{30};              // per scan: plenty, and they share the plane's error
  // a mirror needs all of these
  int min_echoes{8};
  double min_baseline{0.10};      // m the sonar moved over its echoes
  double max_rho_std{0.03};
  double max_alpha_std{0.09};
  double min_width{0.20};
  int min_reflect_tests{20};
  double min_reflect_ratio{0.6};   // of the recent reflection tests (smoothed per scan)
  int min_scans{30};               // scans that tested reflections
  // a mirror whose reflections stop matching is one no longer
  double drop_reflect_ratio{0.3};
  // after this many scans still below this ratio it's settled: not a mirror
  int reject_scans{100};
  double reject_reflect_ratio{0.2};
  double ratio_smoothing{0.1};
  // per scan, so the plane can follow the map as SLAM corrects it
  double rho_walk{0.003};
  double alpha_walk{0.001};
  // While a plane isn't a mirror yet, also try it turned up to +-search_angle
  // about where it echoed: a plane started a few degrees off reflects nothing
  // onto the room, and no small correction can find that out.
  double search_angle{0.26};
  double search_step{0.026};
  int search_min_matches{12};
  double search_gain{1.5};          // ...and needs this many times the current matches
  // Sound can't pass through a mirror. An echo from beyond a plane, on a beam
  // that would have bounced off it, means the plane isn't solid: a doorway
  // between symmetric walls fools the reflection test, not the sonar.
  double through_margin{0.15};
  double through_max_incidence{0.5};  // rad: only beams the mirror would have echoed
  double max_through_share{0.2};      // of (echoes + echoes through)
  // a new plane this close to an existing one is the same surface
  double same_rho{0.08};
  double same_alpha{0.1};
  // cleaning scans
  double clean_margin{0.05};
};

class MirrorTracker
{
public:
  struct Track
  {
    explicit Track(const MirrorEkf & p)
    : plane(p) {}

    MirrorEkf plane;
    double s_min{0.0}, s_max{0.0};  // extent along the plane's tangent (from the lidar)
    double echo_s_min{0.0}, echo_s_max{0.0};  // where the sonar has echoed off it
    int echoes{0};
    int echoes_through{0};    // sonar echoes from beyond the plane
    Eigen::Vector2d first_view{Eigen::Vector2d::Zero()};
    double baseline{0.0};
    int reflect_tests{0}, reflect_hits{0};
    int scans{0};             // scans that tested reflections
    double recent_ratio{0.0};  // smoothed over those scans
    bool confirmed{false};
    bool rejected{false};  // glass, a low box: something the sonar sees, but no mirror
    struct Bin {int through{0}, on{0};};
    std::map<int, Bin> bins;

    double reflectRatio() const {return recent_ratio;}
    double throughShare() const
    {
      return echoes + echoes_through ? static_cast<double>(echoes_through) / (echoes + echoes_through) : 0.0;
    }
    Eigen::Vector2d end(double s) const {return plane.rho() * plane.normal() + s * plane.tangent();}
  };

  explicit MirrorTracker(const MirrorParams & params = MirrorParams{});

  // A sonar echo, with the latest scan to compare it against.
  void addEcho(
    const Eigen::Vector2d & origin, double yaw, double half_fov, double range,
    const WorldScan & scan);
  // Returns true if a mirror was newly confirmed.
  bool addScan(const WorldScan & scan);
  // Cuts beams that pass through a confirmed mirror off at the glass, so
  // everything downstream sees a wall. Returns how many beams changed.
  int clean(WorldScan & scan) const;

  const std::vector<Track> & tracks() const {return tracks_;}

  // Where the echoes went, for the status log.
  struct Counts {int short_or_long{0}, joined{0}, lidar_agrees{0}, candidates{0}, seeds{0};};
  const Counts & counts() const {return counts_;}

private:
  bool lidarDisagrees(const Eigen::Vector2d & echo_point, double half_fov, double range,
    const WorldScan & scan) const;
  void trySeed(const Eigen::Vector2d & latest);
  void updateExtent(Track & t) const;
  void searchAngle(Track & t, const WorldScan & scan, const PointGrid & everything) const;
  void mergeTwins();

  MirrorParams p_;
  std::vector<Track> tracks_;
  struct Candidate {Eigen::Vector2d point, origin;};
  std::deque<Candidate> candidates_;
  Counts counts_;
};

}  // namespace scout_hazards

#endif  // SCOUT_HAZARDS__MIRROR_TRACKER_HPP_
