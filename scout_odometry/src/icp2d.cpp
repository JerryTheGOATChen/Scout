#include "scout_odometry/icp2d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace scout_odometry
{

Eigen::Vector2d Pose2::apply(const Eigen::Vector2d & p) const
{
  const double c = std::cos(th), s = std::sin(th);
  return {x + c * p.x() - s * p.y(), y + s * p.x() + c * p.y()};
}

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.th + b.th)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), wrap(-a.th)};
}

void Keyframe::cellOf(const Eigen::Vector2d & p, int & ix, int & iy) const
{
  ix = static_cast<int>(std::floor(p.x() / cell_));
  iy = static_cast<int>(std::floor(p.y() / cell_));
}

void Keyframe::build(
  const Points & pts, double cell_size, double normal_radius, double angular_resolution)
{
  pts_ = pts;
  cell_ = cell_size;
  grid_.clear();
  for (size_t i = 0; i < pts_.size(); ++i) {
    int ix, iy;
    cellOf(pts_[i], ix, iy);
    grid_[key(ix, iy)].push_back(static_cast<int>(i));
  }
  // Normals from the local spread of neighbours (PCA). Points with no clear
  // line around them (corners, clutter, isolated returns) get no normal and
  // are never matched against.
  normals_.assign(pts_.size(), Eigen::Vector2d::Zero());
  valid_.assign(pts_.size(), 0);
  valid_count_ = 0;
  for (size_t i = 0; i < pts_.size(); ++i) {
    const double radius = std::min(
      0.4, std::max(normal_radius, 3.0 * pts_[i].norm() * angular_resolution));
    const double r2 = radius * radius;
    const int reach = static_cast<int>(std::ceil(radius / cell_));
    int ix, iy;
    cellOf(pts_[i], ix, iy);
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    std::vector<int> nb;
    for (int dx = -reach; dx <= reach; ++dx) {
      for (int dy = -reach; dy <= reach; ++dy) {
        auto it = grid_.find(key(ix + dx, iy + dy));
        if (it == grid_.end()) {continue;}
        for (int j : it->second) {
          if ((pts_[j] - pts_[i]).squaredNorm() <= r2) {
            nb.push_back(j);
            mean += pts_[j];
          }
        }
      }
    }
    if (nb.size() < 3) {continue;}
    mean /= static_cast<double>(nb.size());
    Eigen::Matrix2d C = Eigen::Matrix2d::Zero();
    for (int j : nb) {
      const Eigen::Vector2d d = pts_[j] - mean;
      C += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(C);
    const double l0 = es.eigenvalues()(0), l1 = es.eigenvalues()(1);
    if (l1 <= 0.0 || l0 / l1 > 0.08) {continue;}  // not line-like
    normals_[i] = es.eigenvectors().col(0);
    valid_[i] = 1;
    ++valid_count_;
  }
}

int Keyframe::nearest(const Eigen::Vector2d & q, double max_dist) const
{
  int ix, iy;
  cellOf(q, ix, iy);
  const int reach = static_cast<int>(std::ceil(max_dist / cell_));
  double best = max_dist * max_dist;
  int best_i = -1;
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      auto it = grid_.find(key(ix + dx, iy + dy));
      if (it == grid_.end()) {continue;}
      for (int j : it->second) {
        if (!valid_[j]) {continue;}
        const double d2 = (pts_[j] - q).squaredNorm();
        if (d2 < best) {
          best = d2;
          best_i = j;
        }
      }
    }
  }
  return best_i;
}

IcpResult align(const Keyframe & ref, const Points & src, const Pose2 & guess, const IcpParams & p)
{
  IcpResult res;
  res.pose = guess;
  if (ref.validCount() < 10 || src.size() < 10) {return res;}

  Pose2 T = guess;
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  double sum_we2 = 0.0, sum_w = 0.0;
  int inliers = 0;
  const int half = std::max(1, p.max_iterations / 2);

  for (int it = 0; it < p.max_iterations; ++it) {
    const double a = std::min(1.0, static_cast<double>(it) / half);
    const double gate = p.max_corr_start + a * (p.max_corr_end - p.max_corr_start);
    const double c = std::cos(T.th), s = std::sin(T.th);
    H.setZero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    sum_we2 = sum_w = 0.0;
    inliers = 0;
    for (const auto & ps : src) {
      const Eigen::Vector2d q(T.x + c * ps.x() - s * ps.y(), T.y + s * ps.x() + c * ps.y());
      const int j = ref.nearest(q, gate);
      if (j < 0) {continue;}
      const Eigen::Vector2d & n = ref.normals()[j];
      const double e = n.dot(q - ref.points()[j]);
      const double ae = std::abs(e);
      const double w = ae <= p.huber ? 1.0 : p.huber / ae;
      const Eigen::Vector2d dq(-s * ps.x() - c * ps.y(), c * ps.x() - s * ps.y());
      const Eigen::Vector3d J(n.x(), n.y(), n.dot(dq));
      H += w * J * J.transpose();
      g += w * J * e;
      sum_we2 += w * e * e;
      sum_w += w;
      ++inliers;
    }
    res.iterations = it + 1;
    if (inliers < 10) {return res;}

    Eigen::Vector3d delta = -H.ldlt().solve(g);
    // Degeneracy in translation: look at the 2x2 translation block.
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(H.topLeftCorner<2, 2>());
    const double lmin = es.eigenvalues()(0);
    res.degenerate = lmin < p.degeneracy_ratio * inliers;
    if (res.degenerate) {
      // Keep the prediction along the unconstrained direction (solution
      // remapping): solve only in the well-constrained subspace.
      const Eigen::Vector2d v = es.eigenvectors().col(0);
      const Eigen::Vector2d u = es.eigenvectors().col(1);
      Eigen::Matrix<double, 3, 2> B;
      B << u.x(), 0.0, u.y(), 0.0, 0.0, 1.0;
      const Eigen::Matrix2d Hr = B.transpose() * H * B;
      const Eigen::Vector2d gr = B.transpose() * g;
      delta = B * (-Hr.ldlt().solve(gr));
      res.degenerate_dir = v;
    }
    if (!delta.allFinite()) {return res;}
    T.x += delta(0);
    T.y += delta(1);
    T.th = wrap(T.th + delta(2));
    if (delta.head<2>().norm() < p.converge_eps && std::abs(delta(2)) < p.converge_eps &&
      it >= half)
    {
      break;
    }
  }

  res.pose = T;
  res.inliers = inliers;
  res.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(src.size());
  res.rmse = std::sqrt(sum_we2 / std::max(1e-9, sum_w));
  const double sigma2 = std::max(sum_we2 / std::max(1.0, sum_w - 3.0), 1e-6);
  Eigen::Matrix3d Hreg = H + 1e-9 * Eigen::Matrix3d::Identity();
  res.cov = sigma2 * Hreg.inverse();
  if (res.degenerate) {
    // effectively unknown along the corridor
    const Eigen::Vector2d v = res.degenerate_dir;
    res.cov.topLeftCorner<2, 2>() += 1.0 * v * v.transpose();
  }
  res.ok = res.inlier_ratio >= p.min_inlier_ratio && res.rmse <= p.max_rmse &&
    res.cov.allFinite();
  return res;
}

}  // namespace scout_odometry
