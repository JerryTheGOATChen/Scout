// 2D point-to-line ICP for laser odometry. No ROS in here, so it is unit-tested
// on synthetic scans (test/test_icp2d.cpp).
#ifndef SCOUT_ODOMETRY__ICP2D_HPP_
#define SCOUT_ODOMETRY__ICP2D_HPP_

#include <Eigen/Dense>

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace scout_odometry
{

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double th{0.0};

  Eigen::Vector2d apply(const Eigen::Vector2d & p) const;
};

Pose2 compose(const Pose2 & a, const Pose2 & b);  // a then b (b expressed in a's frame)
Pose2 inverse(const Pose2 & a);
double wrap(double a);

using Points = std::vector<Eigen::Vector2d>;

// The scan everything else is matched against: points, their surface normals
// and a hash grid for nearest-neighbour search.
class Keyframe
{
public:
  // normal_radius: neighbourhood for surface normals near the robot; it grows
  // with range so distant walls, where beams are far apart, still get normals.
  void build(
    const Points & pts, double cell_size, double normal_radius,
    double angular_resolution = 2.0 * M_PI / 360.0);
  // Index of the nearest point with a valid normal within max_dist, or -1.
  int nearest(const Eigen::Vector2d & q, double max_dist) const;

  const Points & points() const {return pts_;}
  const Points & normals() const {return normals_;}
  bool empty() const {return pts_.empty();}
  size_t validCount() const {return valid_count_;}

private:
  int64_t key(int ix, int iy) const {return (static_cast<int64_t>(ix) << 32) ^ (iy & 0xffffffffLL);}
  void cellOf(const Eigen::Vector2d & p, int & ix, int & iy) const;

  Points pts_;
  Points normals_;
  std::vector<uint8_t> valid_;
  size_t valid_count_{0};
  double cell_{0.3};
  std::unordered_map<int64_t, std::vector<int>> grid_;
};

struct IcpParams
{
  int max_iterations{30};
  double max_corr_start{0.30};   // correspondence gate, shrinking...
  double max_corr_end{0.08};     // ...to this over the first half of the iterations
  double huber{0.03};            // robust loss scale, meters
  double converge_eps{1e-5};
  double min_inlier_ratio{0.35};
  double max_rmse{0.06};
  // A translation direction is degenerate when fewer than this fraction of the
  // matched normals constrain it (a long corridor constrains only one axis).
  double degeneracy_ratio{0.04};
};

struct IcpResult
{
  Pose2 pose;
  Eigen::Matrix3d cov{Eigen::Matrix3d::Identity()};  // x, y, theta
  bool ok{false};
  bool degenerate{false};
  Eigen::Vector2d degenerate_dir{Eigen::Vector2d::Zero()};
  int inliers{0};
  double inlier_ratio{0.0};
  double rmse{0.0};
  int iterations{0};
};

// Aligns src (points in the current frame) to ref; guess = current frame's
// pose in ref's frame. Along a degenerate direction the guess is kept.
IcpResult align(const Keyframe & ref, const Points & src, const Pose2 & guess, const IcpParams & p);

}  // namespace scout_odometry

#endif  // SCOUT_ODOMETRY__ICP2D_HPP_
