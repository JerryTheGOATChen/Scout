#include "scout_hazards/mirror_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace scout_hazards
{

namespace
{

double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}

}  // namespace

PointGrid::PointGrid(double cell)
: cell_(cell) {}

void PointGrid::add(const Eigen::Vector2d & p) {cells_[key(p)].push_back(p);}

bool PointGrid::near(const Eigen::Vector2d & q, double r) const
{
  const int ix = static_cast<int>(std::floor(q.x() / cell_));
  const int iy = static_cast<int>(std::floor(q.y() / cell_));
  const int reach = static_cast<int>(std::ceil(r / cell_));
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      const auto it = cells_.find(pack(ix + dx, iy + dy));
      if (it == cells_.end()) {continue;}
      for (const auto & p : it->second) {
        if ((p - q).squaredNorm() < r * r) {return true;}
      }
    }
  }
  return false;
}

int64_t PointGrid::pack(int ix, int iy) {return (static_cast<int64_t>(ix) << 32) ^ (iy & 0xffffffffLL);}

int64_t PointGrid::key(const Eigen::Vector2d & p) const
{
  return pack(static_cast<int>(std::floor(p.x() / cell_)), static_cast<int>(std::floor(p.y() / cell_)));
}

namespace
{



}  // namespace

MirrorEkf::MirrorEkf(double rho, double alpha, double rho_std, double alpha_std)
: rho_(rho), alpha_(alpha)
{
  P_ << rho_std * rho_std, 0.0, 0.0, alpha_std * alpha_std;
}

std::optional<double> MirrorEkf::expectedEcho(
  const Eigen::Vector2d & origin, double yaw, double half_fov, double max_incidence,
  Eigen::RowVector2d * jacobian) const
{
  const Eigen::Vector2d n = normal();
  const double signed_d = n.dot(origin) - rho_;
  const double side = signed_d >= 0.0 ? 1.0 : -1.0;
  const double d = side * signed_d;
  if (d < 1e-3) {return std::nullopt;}

  // The first echo comes from the nearest surface in the cone: straight across
  // to the plane if that direction is inside the cone, else along the cone's edge.
  const double to_plane = wrap(std::atan2(-side * n.y(), -side * n.x()) - yaw);
  double incidence = 0.0;
  if (std::abs(to_plane) > half_fov) {
    incidence = to_plane - std::copysign(half_fov, to_plane);
  }
  if (std::abs(incidence) > max_incidence) {return std::nullopt;}
  const double ci = std::cos(incidence);

  if (jacobian) {
    // d(to_plane)/d(alpha) is 1: turning the plane turns its normal
    *jacobian << -side / ci,
      side * tangent().dot(origin) / ci + d * std::sin(incidence) / (ci * ci);
  }
  return d / ci;
}

void MirrorEkf::correct(const Eigen::RowVector2d & H, double innovation, double S, double var)
{
  const Eigen::Vector2d K = P_ * H.transpose() / S;
  rho_ += K(0) * innovation;
  alpha_ = wrap(alpha_ + K(1) * innovation);
  // Joseph form: stays symmetric and positive
  const Eigen::Matrix2d A = Eigen::Matrix2d::Identity() - K * H;
  P_ = A * P_ * A.transpose() + K * var * K.transpose();
}

MirrorEkf::Update MirrorEkf::updateEcho(
  const Eigen::Vector2d & origin, double yaw, double half_fov, double range, double var,
  double max_incidence, double gate_chi2)
{
  Eigen::RowVector2d H;
  const auto expected = expectedEcho(origin, yaw, half_fov, max_incidence, &H);
  if (!expected) {return Update::NoEcho;}
  const double innovation = range - *expected;
  const double S = (H * P_ * H.transpose())(0, 0) + var;
  if (innovation * innovation / S > gate_chi2) {return Update::Gated;}
  correct(H, innovation, S, var);
  return Update::Used;
}

MirrorEkf::Update MirrorEkf::updatePoint(
  const Eigen::Vector2d & point, double var, double gate_chi2)
{
  // measurement: the point's signed distance from the plane, which should be 0
  Eigen::RowVector2d H;
  H << -1.0, tangent().dot(point);
  const double innovation = -(normal().dot(point) - rho_);
  const double S = (H * P_ * H.transpose())(0, 0) + var;
  if (innovation * innovation / S > gate_chi2) {return Update::Gated;}
  correct(H, innovation, S, var);
  return Update::Used;
}

void MirrorEkf::correct2(
  const Eigen::Matrix2d & H, const Eigen::Vector2d & innovation, const Eigen::Matrix2d & R)
{
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  const Eigen::Matrix2d K = P_ * H.transpose() * S.inverse();
  const Eigen::Vector2d dx = K * innovation;
  rho_ += dx(0);
  alpha_ = wrap(alpha_ + dx(1));
  const Eigen::Matrix2d A = Eigen::Matrix2d::Identity() - K * H;
  P_ = A * P_ * A.transpose() + K * R * K.transpose();
}

void MirrorEkf::addProcessNoise(double rho_var, double alpha_var)
{
  P_(0, 0) += rho_var;
  P_(1, 1) += alpha_var;
}

void MirrorEkf::reset(double rho, double alpha, double rho_std, double alpha_std)
{
  rho_ = rho;
  alpha_ = wrap(alpha);
  P_ << rho_std * rho_std, 0.0, 0.0, alpha_std * alpha_std;
}

MirrorEkf::Update MirrorEkf::updateReflection(
  const Eigen::Vector2d & phantom, const Eigen::Vector2d & real, double point_var,
  double gate_chi2)
{
  // The plane goes through the pair's midpoint, square to the line between them.
  const Eigen::Vector2d mid = 0.5 * (phantom + real);
  const Eigen::Vector2d w = phantom - real;
  const double len = w.norm();
  if (len < 0.1) {return Update::NoEcho;}
  Eigen::Vector2d innovation(-(normal().dot(mid) - rho_), -tangent().dot(w) / len);
  Eigen::Matrix2d H;
  H << -1.0, tangent().dot(mid),
    0.0, -normal().dot(w) / len;
  Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
  R(0, 0) = 0.5 * point_var;
  R(1, 1) = 2.0 * point_var / (len * len);
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  if (innovation.dot(S.ldlt().solve(innovation)) > gate_chi2) {return Update::Gated;}
  correct2(H, innovation, R);
  return Update::Used;
}

MirrorTracker::MirrorTracker(const MirrorParams & params)
: p_(params) {}

bool MirrorTracker::lidarDisagrees(
  const Eigen::Vector2d & echo_point, double half_fov, double range, const WorldScan & scan) const
{
  const Eigen::Vector2d to_echo = echo_point - scan.origin;
  const double d = to_echo.norm();
  const double bearing = std::atan2(to_echo.y(), to_echo.x());
  // the cone as seen from the lidar: wider when the echo is close
  const double half = std::atan2(range * std::tan(half_fov), std::max(d, 0.05)) + p_.cone_margin;
  double nearest = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < scan.angles.size(); ++i) {
    if (std::abs(wrap(scan.angles[i] - bearing)) <= half) {
      nearest = std::min(nearest, scan.ranges[i]);
    }
  }
  return nearest > d + p_.agree_margin;
}

void MirrorTracker::addEcho(
  const Eigen::Vector2d & origin, double yaw, double half_fov, double range,
  const WorldScan & scan)
{
  if (range < p_.min_echo || range > p_.max_echo) {
    ++counts_.short_or_long;
    return;
  }
  const double var = p_.echo_std * p_.echo_std;
  const Eigen::Vector2d u(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector2d point = origin + range * u;
  for (auto & t : tracks_) {
    // did this ping go through a plane it should have bounced off?
    const Eigen::Vector2d n = t.plane.normal();
    const double nu = n.dot(u);
    if (std::abs(nu) < std::cos(p_.through_max_incidence)) {continue;}
    const double crossing = (t.plane.rho() - n.dot(origin)) / nu;
    const double s = t.plane.tangent().dot(origin + crossing * u);
    if (crossing > 0.05 && range > crossing + p_.through_margin && s >= t.s_min && s <= t.s_max) {
      ++t.echoes_through;
    }
  }
  for (auto & t : tracks_) {
    // a settled non-mirror keeps the echoes off itself (so it isn't found
    // again), but no longer grows
    const double margin = t.rejected ? 0.0 : p_.echo_margin;
    const double s = t.plane.tangent().dot(point);
    if (s < t.echo_s_min - margin || s > t.echo_s_max + margin) {continue;}
    if (t.plane.updateEcho(origin, yaw, half_fov, range, var, p_.max_incidence, p_.gate_chi2) ==
      MirrorEkf::Update::Used)
    {
      ++t.echoes;
      ++counts_.joined;
      t.baseline = std::max(t.baseline, (origin - t.first_view).norm());
      t.echo_s_min = std::min(t.echo_s_min, s);
      t.echo_s_max = std::max(t.echo_s_max, s);
      return;
    }
  }
  if (!lidarDisagrees(point, half_fov, range, scan)) {
    ++counts_.lidar_agrees;
    return;
  }
  ++counts_.candidates;
  candidates_.push_back({point, origin});
  while (candidates_.size() > p_.max_candidates) {candidates_.pop_front();}
  trySeed(point);
}

void MirrorTracker::trySeed(const Eigen::Vector2d & latest)
{
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  int n = 0;
  for (const auto & c : candidates_) {
    if ((c.point - latest).norm() <= p_.seed_radius) {
      mean += c.point;
      ++n;
    }
  }
  if (n < p_.seed_echoes) {return;}
  mean /= n;
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto & c : candidates_) {
    if ((c.point - latest).norm() <= p_.seed_radius) {
      cov += (c.point - mean) * (c.point - mean).transpose();
    }
  }
  cov /= n;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es;
  es.computeDirect(cov);
  if (std::sqrt(std::max(es.eigenvalues()(0), 0.0)) > p_.seed_max_std ||
    std::sqrt(std::max(es.eigenvalues()(1), 0.0)) < p_.seed_min_spread)
  {
    return;
  }

  const Eigen::Vector2d normal = es.eigenvectors().col(0);
  MirrorEkf plane(normal.dot(mean), std::atan2(normal.y(), normal.x()),
    p_.seed_rho_std, p_.seed_alpha_std);
  // already known (the echoes just didn't pass its gate): don't start a twin
  for (const auto & t : tracks_) {
    const double cos_d = t.plane.normal().dot(plane.normal());
    const double rho_d = cos_d >= 0.0 ? t.plane.rho() - plane.rho() : t.plane.rho() + plane.rho();
    const double s = t.plane.tangent().dot(mean);
    if (std::abs(cos_d) > std::cos(p_.same_alpha) && std::abs(rho_d) < p_.same_rho &&
      s >= t.echo_s_min - p_.echo_margin && s <= t.echo_s_max + p_.echo_margin)
    {
      return;
    }
  }
  Track t(plane);
  t.echo_s_min = std::numeric_limits<double>::infinity();
  t.echo_s_max = -std::numeric_limits<double>::infinity();
  bool first = true;
  std::deque<Candidate> kept;
  for (const auto & c : candidates_) {
    if ((c.point - latest).norm() > p_.seed_radius) {
      kept.push_back(c);
      continue;
    }
    if (first) {
      t.first_view = c.origin;
      first = false;
    }
    t.baseline = std::max(t.baseline, (c.origin - t.first_view).norm());
    ++t.echoes;
    const double s = plane.tangent().dot(c.point);
    t.echo_s_min = std::min(t.echo_s_min, s);
    t.echo_s_max = std::max(t.echo_s_max, s);
  }
  t.s_min = t.echo_s_min;
  t.s_max = t.echo_s_max;
  candidates_ = kept;
  tracks_.push_back(t);
  ++counts_.seeds;
}

void MirrorTracker::updateExtent(Track & t) const
{
  // Runs of bins where beams go through the plane (one bad bin doesn't break
  // a run); the mirror is the run that covers where the sonar echoed.
  const auto good = [this](const Track::Bin & b) {
      return b.through >= p_.bin_min_through && b.through >= p_.bin_min_share * (b.through + b.on);
    };
  const auto overlap = [&t](double lo, double hi) {
      return std::min(hi, t.echo_s_max) - std::max(lo, t.echo_s_min);
    };
  double best_lo = 0.0, best_hi = 0.0, best_overlap = -std::numeric_limits<double>::infinity();
  bool in_run = false;
  int from = 0, to = 0, last = 0;
  const auto close_run = [&]() {
      const double lo = from * p_.bin_size, hi = (to + 1) * p_.bin_size;
      if (overlap(lo, hi) > best_overlap) {
        best_overlap = overlap(lo, hi);
        best_lo = lo;
        best_hi = hi;
      }
    };
  for (const auto & [k, b] : t.bins) {
    if (in_run && k > last + 2) {
      close_run();
      in_run = false;
    }
    last = k;
    if (!good(b)) {continue;}
    if (!in_run) {
      from = k;
      in_run = true;
    }
    to = k;
  }
  if (in_run) {close_run();}
  if (best_overlap > -p_.bin_size) {
    t.s_min = best_lo;
    t.s_max = best_hi;
  } else {  // no through-beams near the echoes (yet)
    t.s_min = t.echo_s_min;
    t.s_max = t.echo_s_max;
  }
}

void MirrorTracker::searchAngle(Track & t, const WorldScan & scan, const PointGrid & everything) const
{
  // turn the plane about the middle of where it echoed
  const Eigen::Vector2d pivot = t.plane.rho() * t.plane.normal() +
    0.5 * (t.echo_s_min + t.echo_s_max) * t.plane.tangent();
  const double half_span = 0.5 * (t.echo_s_max - t.echo_s_min) + p_.echo_margin;
  const auto matches = [&](double alpha) {
      const Eigen::Vector2d n(std::cos(alpha), std::sin(alpha)), tangent(-n.y(), n.x());
      const double rho = n.dot(pivot);
      const double side = n.dot(scan.origin) - rho >= 0.0 ? 1.0 : -1.0;
      PointGrid front(0.1);
      std::vector<Eigen::Vector2d> behind;
      for (size_t i = 0; i < scan.ranges.size(); ++i) {
        if (!std::isfinite(scan.ranges[i])) {continue;}
        const Eigen::Vector2d u(std::cos(scan.angles[i]), std::sin(scan.angles[i]));
        const Eigen::Vector2d p = scan.origin + scan.ranges[i] * u;
        const double dist = side * (n.dot(p) - rho);
        if (dist > p_.on_plane) {
          front.add(p);
          continue;
        }
        const double nu = n.dot(u);
        if (dist > -p_.reflect_min_depth || std::abs(nu) < p_.min_cos ||
          i % p_.reflect_decimate)
        {
          continue;
        }
        const double crossing = (rho - n.dot(scan.origin)) / nu;
        const double s = tangent.dot(scan.origin + crossing * u) - tangent.dot(pivot);
        if (crossing > 0.05 && std::abs(s) <= half_span) {behind.push_back(p);}
      }
      int hits = 0;
      for (const auto & q : behind) {
        const Eigen::Vector2d m = q - 2.0 * (n.dot(q) - rho) * n;
        const Eigen::Vector2d mid = 0.5 * (q + m);
        const bool on_glass = std::abs(tangent.dot(mid) - tangent.dot(pivot)) <= half_span;
        if (on_glass && everything.near(mid, p_.midpoint_clear)) {continue;}
        if (front.near(m, p_.reflect_match)) {++hits;}
      }
      return hits;
    };
  const double a0 = t.plane.alpha();
  const int current = matches(a0);
  int best = current;
  double best_alpha = a0;
  for (double d = -p_.search_angle; d <= p_.search_angle + 1e-9; d += p_.search_step) {
    const int m = matches(a0 + d);
    if (m > best) {
      best = m;
      best_alpha = a0 + d;
    }
  }
  if (best >= p_.search_min_matches && best >= p_.search_gain * std::max(current, 1)) {
    const Eigen::Vector2d n(std::cos(best_alpha), std::sin(best_alpha));
    t.plane.reset(n.dot(pivot), best_alpha, p_.seed_rho_std / 2, p_.search_step);
    t.recent_ratio = 0.0;
    t.scans = 0;  // judge it afresh
    t.bins.clear();
  }
}

bool MirrorTracker::addScan(const WorldScan & scan)
{
  bool newly_confirmed = false;
  const double point_var = p_.point_std * p_.point_std;
  PointGrid everything(0.1);
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    if (std::isfinite(scan.ranges[i])) {
      everything.add(scan.origin + scan.ranges[i] *
        Eigen::Vector2d(std::cos(scan.angles[i]), std::sin(scan.angles[i])));
    }
  }
  for (auto & t : tracks_) {
    if (t.rejected) {continue;}
    if (!t.confirmed && t.recent_ratio < p_.min_reflect_ratio) {searchAngle(t, scan, everything);}
    const Eigen::Vector2d n = t.plane.normal(), tangent = t.plane.tangent();
    const double rho = t.plane.rho();
    const double side = n.dot(scan.origin) - rho >= 0.0 ? 1.0 : -1.0;

    // what the lidar sees directly, on the robot's side of the plane
    std::vector<Eigen::Vector2d> front;
    front.reserve(scan.ranges.size());
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      if (!std::isfinite(scan.ranges[i])) {continue;}
      const Eigen::Vector2d p = scan.origin + scan.ranges[i] *
        Eigen::Vector2d(std::cos(scan.angles[i]), std::sin(scan.angles[i]));
      if (side * (n.dot(p) - rho) > p_.on_plane) {front.push_back(p);}
    }

    // how far a reflection can land from its real point given the plane's
    // uncertainty: pairs within this refine the plane
    const double d_far = 4.0;
    const double pair_gate = std::clamp(2.0 * (std::sqrt(t.plane.covariance()(0, 0)) +
      d_far * std::sqrt(t.plane.covariance()(1, 1))), p_.reflect_match, p_.pair_gate_max);
    std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> pairs;
    const int tests_before = t.reflect_tests, hits_before = t.reflect_hits;
    int decimate = 0;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const Eigen::Vector2d u(std::cos(scan.angles[i]), std::sin(scan.angles[i]));
      const double nu = n.dot(u);
      if (std::abs(nu) < p_.min_cos) {continue;}
      const double crossing = (rho - n.dot(scan.origin)) / nu;  // along the beam
      if (crossing <= 0.05) {continue;}
      const double s = tangent.dot(scan.origin + crossing * u);
      // anchored on the sonar's echoes: the lidar's own extent would feed on
      // itself (and on other mirrors' fake rooms)
      if (s < t.echo_s_min - p_.search_margin || s > t.echo_s_max + p_.search_margin) {continue;}

      const double r = scan.ranges[i];
      // no return proves nothing: walls seen at a shallow angle often give none
      if (!std::isfinite(r)) {continue;}
      auto & bin = t.bins[static_cast<int>(std::floor(s / p_.bin_size))];
      if (r > crossing + p_.through) {
        ++bin.through;
        if (r < crossing + p_.reflect_min_depth || ++decimate % p_.reflect_decimate != 0) {
          continue;
        }
        // A point behind a mirror, reflected back, lands on something real.
        const Eigen::Vector2d q = scan.origin + r * u;
        const Eigen::Vector2d mirrored = q - 2.0 * (n.dot(q) - rho) * n;
        const Eigen::Vector2d mid = 0.5 * (q + mirrored);
        const double s_mid = tangent.dot(mid);
        if (s_mid >= t.s_min - p_.bin_size && s_mid <= t.s_max + p_.bin_size &&
          everything.near(mid, p_.midpoint_clear))
        {
          continue;
        }
        ++t.reflect_tests;
        const Eigen::Vector2d * nearest = nullptr;
        double best = pair_gate * pair_gate;
        for (const auto & f : front) {
          const double d2 = (f - mirrored).squaredNorm();
          if (d2 < best) {
            best = d2;
            nearest = &f;
          }
        }
        if (!nearest) {continue;}
        if (best < p_.reflect_match * p_.reflect_match) {++t.reflect_hits;}
        pairs.emplace_back(q, *nearest);
      } else if (std::abs(r - crossing) <= p_.on_plane) {
        ++bin.on;
        // the frame, the wall it hangs on: near where it echoed, not anywhere
        // on the infinite line (walls crossing it would pin it down wrongly)
        if (s >= t.echo_s_min - p_.echo_margin && s <= t.echo_s_max + p_.echo_margin) {
          t.plane.updatePoint(scan.origin + r * u, point_var, p_.gate_chi2);
        }
      }
    }
    const int tests = t.reflect_tests - tests_before;
    if (tests >= 5) {
      const double ratio = static_cast<double>(t.reflect_hits - hits_before) / tests;
      t.recent_ratio = t.scans == 0 ? ratio :
        (1.0 - p_.ratio_smoothing) * t.recent_ratio + p_.ratio_smoothing * ratio;
      ++t.scans;
    }
    t.plane.addProcessNoise(p_.rho_walk * p_.rho_walk, p_.alpha_walk * p_.alpha_walk);
    // spread over the scan, not all from one end
    const size_t step = std::max<size_t>(1, pairs.size() / p_.max_pairs);
    for (size_t k = 0; k < pairs.size(); k += step) {
      t.plane.updateReflection(pairs[k].first, pairs[k].second, point_var, p_.gate_chi2);
    }
    updateExtent(t);

    if (t.confirmed && ((t.scans >= p_.min_scans && t.reflectRatio() < p_.drop_reflect_ratio) ||
      t.throughShare() > p_.max_through_share))
    {
      t.confirmed = false;
    }
    if (!t.confirmed && !t.rejected && t.scans >= p_.reject_scans &&
      t.reflectRatio() < p_.reject_reflect_ratio)
    {
      t.rejected = true;
    }
    if (!t.confirmed && !t.rejected && t.echoes >= p_.min_echoes && t.baseline >= p_.min_baseline &&
      std::sqrt(t.plane.covariance()(0, 0)) <= p_.max_rho_std &&
      std::sqrt(t.plane.covariance()(1, 1)) <= p_.max_alpha_std &&
      t.s_max - t.s_min >= p_.min_width && t.reflect_tests >= p_.min_reflect_tests &&
      t.scans >= p_.min_scans && t.throughShare() <= p_.max_through_share &&
      t.reflectRatio() >= p_.min_reflect_ratio)
    {
      t.confirmed = true;
      newly_confirmed = true;
    }
  }
  mergeTwins();
  return newly_confirmed;
}

void MirrorTracker::mergeTwins()
{
  // Two planes on one surface (one started before the other had settled):
  // keep the one with more echoes. Overlapping and nearly the same line.
  for (size_t i = 0; i < tracks_.size(); ++i) {
    for (size_t j = i + 1; j < tracks_.size(); ++j) {
      const Track & a = tracks_[i];
      const Track & b = tracks_[j];
      if (a.rejected || b.rejected) {continue;}
      const double cos_d = a.plane.normal().dot(b.plane.normal());
      const double rho_d = cos_d >= 0.0 ? a.plane.rho() - b.plane.rho() :
        a.plane.rho() + b.plane.rho();
      if (std::abs(cos_d) < std::cos(p_.same_alpha) || std::abs(rho_d) > 2.0 * p_.same_rho) {
        continue;
      }
      // b's extent along a's tangent
      const double b0 = a.plane.tangent().dot(b.end(b.s_min));
      const double b1 = a.plane.tangent().dot(b.end(b.s_max));
      if (std::min(a.s_max, std::max(b0, b1)) - std::max(a.s_min, std::min(b0, b1)) <= 0.0) {
        continue;
      }
      const size_t loser = (a.confirmed != b.confirmed) ? (a.confirmed ? j : i) :
        (a.echoes >= b.echoes ? j : i);
      tracks_.erase(tracks_.begin() + static_cast<long>(loser));
      mergeTwins();
      return;
    }
  }
}

int MirrorTracker::clean(WorldScan & scan) const
{
  int changed = 0;
  for (const auto & t : tracks_) {
    if (!t.confirmed) {continue;}
    const Eigen::Vector2d n = t.plane.normal(), tangent = t.plane.tangent();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const Eigen::Vector2d u(std::cos(scan.angles[i]), std::sin(scan.angles[i]));
      const double nu = n.dot(u);
      if (std::abs(nu) < 1e-3) {continue;}
      const double crossing = (t.plane.rho() - n.dot(scan.origin)) / nu;
      if (crossing <= 0.05 || scan.ranges[i] <= crossing + p_.clean_margin) {continue;}
      const double s = tangent.dot(scan.origin + crossing * u);
      if (s < t.s_min || s > t.s_max) {continue;}
      scan.ranges[i] = crossing;
      ++changed;
    }
  }
  return changed;
}

}  // namespace scout_hazards
