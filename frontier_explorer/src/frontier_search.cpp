// Copyright 2026 Jasser Zaag
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "frontier_explorer/frontier_search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <queue>
#include <utility>
#include <vector>

namespace frontier_explorer
{

bool GridMap::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (resolution <= 0.0) {
    return false;
  }
  const double fx = std::floor((wx - origin_x) / resolution);
  const double fy = std::floor((wy - origin_y) / resolution);
  if (fx < 0.0 || fy < 0.0 || fx >= width || fy >= height) {
    return false;
  }
  mx = static_cast<unsigned int>(fx);
  my = static_cast<unsigned int>(fy);
  return true;
}

Point2D GridMap::mapToWorld(unsigned int mx, unsigned int my) const
{
  return Point2D{
    origin_x + (mx + 0.5) * resolution,
    origin_y + (my + 0.5) * resolution};
}

CellState classify(int8_t value, int free_threshold)
{
  if (value < 0) {
    return CellState::kUnknown;
  }
  return value <= free_threshold ? CellState::kFree : CellState::kOccupied;
}

namespace
{

constexpr int kDx4[4] = {1, -1, 0, 0};
constexpr int kDy4[4] = {0, 0, 1, -1};
constexpr int kDx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int kDy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

bool inBounds(const GridMap & map, int x, int y)
{
  return x >= 0 && y >= 0 && x < static_cast<int>(map.width) && y < static_cast<int>(map.height);
}

bool isFree(const GridMap & map, int x, int y, int free_threshold)
{
  return classify(map.value(x, y), free_threshold) == CellState::kFree;
}

bool isFrontierCell(const GridMap & map, int x, int y, int free_threshold)
{
  if (!isFree(map, x, y, free_threshold)) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    const int nx = x + kDx4[i];
    const int ny = y + kDy4[i];
    if (inBounds(map, nx, ny) && map.value(nx, ny) < 0) {
      return true;
    }
  }
  return false;
}

/// The robot cell may be unknown or occupied (e.g. right after startup). Find the
/// closest free cell with a breadth-first search over all cells.
bool nearestFreeCell(
  const GridMap & map, unsigned int sx, unsigned int sy, int free_threshold,
  unsigned int & fx, unsigned int & fy)
{
  std::vector<bool> visited(map.data.size(), false);
  std::queue<std::pair<int, int>> queue;
  queue.emplace(sx, sy);
  visited[map.index(sx, sy)] = true;
  while (!queue.empty()) {
    const auto [x, y] = queue.front();
    queue.pop();
    if (isFree(map, x, y, free_threshold)) {
      fx = x;
      fy = y;
      return true;
    }
    for (int i = 0; i < 4; ++i) {
      const int nx = x + kDx4[i];
      const int ny = y + kDy4[i];
      if (inBounds(map, nx, ny) && !visited[map.index(nx, ny)]) {
        visited[map.index(nx, ny)] = true;
        queue.emplace(nx, ny);
      }
    }
  }
  return false;
}

}  // namespace

std::vector<Frontier> findFrontiers(
  const GridMap & map, const Point2D & robot, const FrontierSearchParams & params)
{
  std::vector<Frontier> frontiers;
  if (map.width == 0 || map.height == 0 ||
    map.data.size() != static_cast<std::size_t>(map.width) * map.height)
  {
    return frontiers;
  }

  unsigned int rx = 0;
  unsigned int ry = 0;
  unsigned int sx = 0;
  unsigned int sy = 0;
  if (!map.worldToMap(robot.x, robot.y, rx, ry) ||
    !nearestFreeCell(map, rx, ry, params.free_threshold, sx, sy))
  {
    return frontiers;
  }

  // distance[i] < 0 means "not reached yet" by the outer search.
  std::vector<int> distance(map.data.size(), -1);
  std::vector<bool> in_frontier(map.data.size(), false);

  // Outer BFS: walk through free space only, so every frontier found is reachable.
  std::queue<std::pair<int, int>> free_queue;
  free_queue.emplace(sx, sy);
  distance[map.index(sx, sy)] = 0;

  while (!free_queue.empty()) {
    const auto [x, y] = free_queue.front();
    free_queue.pop();
    const std::size_t idx = map.index(x, y);

    if (!in_frontier[idx] && isFrontierCell(map, x, y, params.free_threshold)) {
      // Inner BFS: grow a cluster of connected frontier cells (8-connectivity).
      Frontier frontier;
      frontier.distance = distance[idx] * map.resolution;
      std::queue<std::pair<int, int>> cluster_queue;
      cluster_queue.emplace(x, y);
      in_frontier[idx] = true;
      double sum_x = 0.0;
      double sum_y = 0.0;
      while (!cluster_queue.empty()) {
        const auto [cx, cy] = cluster_queue.front();
        cluster_queue.pop();
        const Point2D p = map.mapToWorld(cx, cy);
        frontier.cells.push_back(p);
        sum_x += p.x;
        sum_y += p.y;
        for (int i = 0; i < 8; ++i) {
          const int nx = cx + kDx8[i];
          const int ny = cy + kDy8[i];
          if (inBounds(map, nx, ny) && !in_frontier[map.index(nx, ny)] &&
            isFrontierCell(map, nx, ny, params.free_threshold))
          {
            in_frontier[map.index(nx, ny)] = true;
            cluster_queue.emplace(nx, ny);
          }
        }
      }

      if (frontier.size() >= params.min_frontier_size) {
        const double n = static_cast<double>(frontier.size());
        frontier.centroid = Point2D{sum_x / n, sum_y / n};
        // The centroid of a curved frontier can lie in unknown space or in a wall,
        // so the goal is the real frontier cell closest to it.
        double best = std::numeric_limits<double>::max();
        for (const auto & c : frontier.cells) {
          const double d = std::hypot(c.x - frontier.centroid.x, c.y - frontier.centroid.y);
          if (d < best) {
            best = d;
            frontier.goal = c;
          }
        }
        frontiers.push_back(std::move(frontier));
      }
    }

    for (int i = 0; i < 4; ++i) {
      const int nx = x + kDx4[i];
      const int ny = y + kDy4[i];
      if (inBounds(map, nx, ny) && distance[map.index(nx, ny)] < 0 &&
        isFree(map, nx, ny, params.free_threshold))
      {
        distance[map.index(nx, ny)] = distance[idx] + 1;
        free_queue.emplace(nx, ny);
      }
    }
  }
  return frontiers;
}

std::size_t countUnknownInRadius(const GridMap & map, const Point2D & center, double radius)
{
  if (map.resolution <= 0.0 || radius <= 0.0) {
    return 0;
  }
  const int r = static_cast<int>(std::ceil(radius / map.resolution));
  unsigned int cx = 0;
  unsigned int cy = 0;
  if (!map.worldToMap(center.x, center.y, cx, cy)) {
    return 0;
  }
  std::size_t count = 0;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const int x = static_cast<int>(cx) + dx;
      const int y = static_cast<int>(cy) + dy;
      if (!inBounds(map, x, y)) {
        continue;
      }
      if (std::hypot(dx, dy) * map.resolution <= radius && map.value(x, y) < 0) {
        ++count;
      }
    }
  }
  return count;
}

bool pointInPolygon(const Point2D & p, const std::vector<Point2D> & polygon)
{
  if (polygon.size() < 3) {
    return true;
  }
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Point2D & a = polygon[i];
    const Point2D & b = polygon[j];
    // Does a horizontal ray from p to +x cross the edge a-b?
    if ((a.y > p.y) != (b.y > p.y) &&
      p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
    {
      inside = !inside;
    }
  }
  return inside;
}

std::optional<Point2D> pickGoal(const Frontier & frontier, const GoalConstraints & constraints)
{
  std::vector<Point2D> cells = frontier.cells;
  const Point2D c = frontier.centroid;
  std::sort(
    cells.begin(), cells.end(), [&c](const Point2D & a, const Point2D & b) {
      return std::hypot(a.x - c.x, a.y - c.y) < std::hypot(b.x - c.x, b.y - c.y);
    });
  for (const auto & cell : cells) {
    const Point2D & r = constraints.robot;
    if (std::hypot(cell.x - r.x, cell.y - r.y) < constraints.min_distance) {
      continue;
    }
    if (constraints.costmap) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!constraints.costmap->worldToMap(cell.x, cell.y, mx, my)) {
        continue;
      }
      const int8_t cost = constraints.costmap->value(mx, my);
      if (cost < 0 || cost > constraints.max_cost) {
        continue;
      }
    }
    return cell;
  }
  return std::nullopt;
}

}  // namespace frontier_explorer
