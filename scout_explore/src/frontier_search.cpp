#include "scout_explore/frontier_search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <utility>

namespace scout_explore
{

void Grid::worldToCell(double wx, double wy, int & cx, int & cy) const
{
  cx = static_cast<int>(std::floor((wx - origin_x) / resolution));
  cy = static_cast<int>(std::floor((wy - origin_y) / resolution));
}

void Grid::cellToWorld(int cx, int cy, double & wx, double & wy) const
{
  wx = origin_x + (cx + 0.5) * resolution;
  wy = origin_y + (cy + 0.5) * resolution;
}

namespace
{
const int kDx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
const int kDy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

bool traversable(const Grid & g, int i, const SearchParams & p)
{
  const int8_t v = g.data[i];
  return v >= 0 && v <= p.max_traversable;
}
}  // namespace

SearchResult findFrontiers(const Grid & g, double robot_x, double robot_y, const SearchParams & p)
{
  SearchResult out;
  const int n = g.width * g.height;
  if (n == 0 || static_cast<int>(g.data.size()) != n) {return out;}

  for (int i = 0; i < n; ++i) {
    if (g.data[i] >= 0) {out.known_m2 += g.resolution * g.resolution;}
  }

  // Start cell: the robot's, or the nearest traversable one (the robot may sit
  // in a wall's inflation after a near miss).
  int sx, sy;
  g.worldToCell(robot_x, robot_y, sx, sy);
  int start = -1;
  const int reach = static_cast<int>(std::ceil(p.start_search_radius / g.resolution));
  double best_d2 = std::numeric_limits<double>::max();
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const int x = sx + dx, y = sy + dy;
      if (!g.inBounds(x, y) || !traversable(g, g.index(x, y), p)) {continue;}
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        start = g.index(x, y);
      }
    }
  }
  if (start < 0) {return out;}
  out.start_found = true;

  // Dijkstra with a penalty for cells near obstacles.
  std::vector<float> dist(n, std::numeric_limits<float>::infinity());
  std::vector<int> parent(n, -1);
  using QE = std::pair<float, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  dist[start] = 0.0f;
  pq.push({0.0f, start});
  while (!pq.empty()) {
    const auto [d, i] = pq.top();
    pq.pop();
    if (d > dist[i]) {continue;}
    const int x = i % g.width, y = i / g.width;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (!g.inBounds(nx, ny)) {continue;}
      const int j = g.index(nx, ny);
      if (!traversable(g, j, p)) {continue;}
      if (k >= 4) {  // no corner cutting between two blocked cells
        if (!traversable(g, g.index(x + kDx8[k], y), p) ||
          !traversable(g, g.index(x, y + kDy8[k]), p)) {continue;}
      }
      const float step = (k < 4 ? 1.0f : 1.41421356f) *
        (1.0f + static_cast<float>(p.cost_weight * g.data[j] / 98.0));
      const float nd = d + step;
      if (nd < dist[j]) {
        dist[j] = nd;
        parent[j] = i;
        pq.push({nd, j});
      }
    }
  }

  // Frontier cells: reached, with an unknown 4-neighbour.
  std::vector<uint8_t> is_frontier(n, 0);
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(dist[i])) {continue;}
    const int x = i % g.width, y = i / g.width;
    for (int k = 0; k < 4; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (g.inBounds(nx, ny) && g.data[g.index(nx, ny)] < 0) {
        is_frontier[i] = 1;
        break;
      }
    }
  }

  // Integral image of unknown cells for O(1) area counts.
  std::vector<int> integral((g.width + 1) * (g.height + 1), 0);
  for (int y = 0; y < g.height; ++y) {
    int row = 0;
    for (int x = 0; x < g.width; ++x) {
      row += g.data[g.index(x, y)] < 0 ? 1 : 0;
      integral[(y + 1) * (g.width + 1) + (x + 1)] = integral[y * (g.width + 1) + (x + 1)] + row;
    }
  }
  auto unknownIn = [&](int cx, int cy, int r) {
      const int x0 = std::max(0, cx - r), y0 = std::max(0, cy - r);
      const int x1 = std::min(g.width, cx + r + 1), y1 = std::min(g.height, cy + r + 1);
      const int W = g.width + 1;
      return integral[y1 * W + x1] - integral[y0 * W + x1] - integral[y1 * W + x0] +
             integral[y0 * W + x0];
    };

  const int min_cells = std::max(1, static_cast<int>(std::ceil(p.min_frontier_size / g.resolution)));
  const int info_r = static_cast<int>(std::ceil(p.info_radius / g.resolution));
  const int backoff_steps = static_cast<int>(std::round(p.goal_backoff / g.resolution));

  // Cluster frontier cells (8-connected), then split long clusters into
  // pieces of at most max_frontier_length by binning.
  std::vector<uint8_t> seen(n, 0);
  for (int s = 0; s < n; ++s) {
    if (!is_frontier[s] || seen[s]) {continue;}
    std::vector<int> cluster;
    std::queue<int> q;
    q.push(s);
    seen[s] = 1;
    while (!q.empty()) {
      const int i = q.front();
      q.pop();
      cluster.push_back(i);
      const int x = i % g.width, y = i / g.width;
      for (int k = 0; k < 8; ++k) {
        const int nx = x + kDx8[k], ny = y + kDy8[k];
        if (!g.inBounds(nx, ny)) {continue;}
        const int j = g.index(nx, ny);
        if (is_frontier[j] && !seen[j]) {
          seen[j] = 1;
          q.push(j);
        }
      }
    }
    if (static_cast<int>(cluster.size()) < min_cells) {continue;}

    std::map<std::pair<int, int>, std::vector<int>> pieces;
    const double L = std::max(p.max_frontier_length, g.resolution * 4);
    for (int i : cluster) {
      double wx, wy;
      g.cellToWorld(i % g.width, i / g.width, wx, wy);
      pieces[{static_cast<int>(std::floor(wx / L)), static_cast<int>(std::floor(wy / L))}].push_back(i);
    }
    for (auto & kv : pieces) {
      const auto & cells = kv.second;
      if (static_cast<int>(cells.size()) < min_cells) {continue;}
      Frontier f;
      double cx = 0, cy = 0;
      for (int i : cells) {
        double wx, wy;
        g.cellToWorld(i % g.width, i / g.width, wx, wy);
        cx += wx;
        cy += wy;
        f.cells.emplace_back(wx, wy);
      }
      cx /= cells.size();
      cy /= cells.size();
      f.centroid_x = cx;
      f.centroid_y = cy;
      f.size_m = cells.size() * g.resolution;
      // goal: the frontier cell nearest the centroid that is out of the walls'
      // inflation, then back along the path into known space
      int goal = -1;
      double best = std::numeric_limits<double>::max();
      for (int i : cells) {
        if (g.data[i] > p.max_goal_cost) {continue;}
        double wx, wy;
        g.cellToWorld(i % g.width, i / g.width, wx, wy);
        const double d2 = (wx - cx) * (wx - cx) + (wy - cy) * (wy - cy);
        if (d2 < best) {
          best = d2;
          goal = i;
        }
      }
      if (goal < 0) {continue;}
      f.path_m = dist[goal] * g.resolution;
      int gi = goal;
      for (int k = 0; k < backoff_steps && parent[gi] >= 0; ++k) {
        if (g.data[parent[gi]] > p.max_goal_cost) {break;}
        gi = parent[gi];
      }
      g.cellToWorld(gi % g.width, gi / g.width, f.goal_x, f.goal_y);
      int ccx, ccy;
      g.worldToCell(cx, cy, ccx, ccy);
      f.unknown_m2 = unknownIn(ccx, ccy, info_r) * g.resolution * g.resolution;
      if (f.unknown_m2 < p.min_unknown_area) {continue;}
      out.frontiers.push_back(std::move(f));
    }
  }
  return out;
}

}  // namespace scout_explore
