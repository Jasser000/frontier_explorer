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

#ifndef FRONTIER_EXPLORER__FRONTIER_SEARCH_HPP_
#define FRONTIER_EXPLORER__FRONTIER_SEARCH_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

// This header has no ROS dependency on purpose: the algorithm can be unit tested
// and reused without a running ROS system.

namespace frontier_explorer
{

/// A point in the map frame [m].
struct Point2D
{
  double x{0.0};
  double y{0.0};
};

/// Minimal, ROS-free copy of nav_msgs/OccupancyGrid.
struct GridMap
{
  unsigned int width{0};
  unsigned int height{0};
  double resolution{0.05};  // [m/cell]
  double origin_x{0.0};     // world position of the corner of cell (0, 0) [m]
  double origin_y{0.0};
  std::vector<int8_t> data;  // row-major: -1 unknown, 0 free ... 100 occupied

  std::size_t index(unsigned int mx, unsigned int my) const
  {
    return static_cast<std::size_t>(my) * width + mx;
  }
  int8_t value(unsigned int mx, unsigned int my) const {return data[index(mx, my)];}

  /// World [m] -> cell. Returns false when the point is outside the grid.
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const;
  /// Cell -> world coordinates of the cell centre [m].
  Point2D mapToWorld(unsigned int mx, unsigned int my) const;
};

enum class CellState { kFree, kOccupied, kUnknown };

/// Classify an occupancy value. Values in [0, free_threshold] are free.
CellState classify(int8_t value, int free_threshold);

struct FrontierSearchParams
{
  int free_threshold{25};             // occupancy values <= this are free
  std::size_t min_frontier_size{5};   // clusters with fewer cells are ignored
};

struct Frontier
{
  std::vector<Point2D> cells;  // world coordinates of every frontier cell
  Point2D centroid;            // mean of the cells
  Point2D goal;                // the frontier cell closest to the centroid
  double distance{0.0};        // path length from the robot to the closest cell [m]

  std::size_t size() const {return cells.size();}
};

/// Find every frontier reachable from `robot` through free space.
///
/// A frontier cell is a free cell with at least one unknown 4-neighbour.
/// Frontier cells that touch each other (8-connectivity) form one Frontier.
std::vector<Frontier> findFrontiers(
  const GridMap & map, const Point2D & robot, const FrontierSearchParams & params);

/// Rules a goal point must satisfy. Leave `costmap` null to skip the cost check.
struct GoalConstraints
{
  Point2D robot;                     // current robot position [m]
  double min_distance{0.0};          // goals closer to the robot are useless [m]
  const GridMap * costmap{nullptr};  // optional Nav2 costmap (0..100, -1 unknown)
  int max_cost{100};                 // highest acceptable costmap value
};

/// The frontier cell closest to the centroid that satisfies `constraints`.
/// Empty when no cell of this frontier is acceptable.
std::optional<Point2D> pickGoal(const Frontier & frontier, const GoalConstraints & constraints);

// --- Goal scoring and filtering helpers -------------------------------------
/// Number of unknown cells within `radius` [m] of `center`: an estimate of how much
/// new area the robot would see from there ("information gain").
std::size_t countUnknownInRadius(const GridMap & map, const Point2D & center, double radius);

/// True when `p` is inside the polygon (ray casting). Polygons with fewer than
/// 3 vertices mean "no boundary" and contain every point.
bool pointInPolygon(const Point2D & p, const std::vector<Point2D> & polygon);

}  // namespace frontier_explorer
#endif  // FRONTIER_EXPLORER__FRONTIER_SEARCH_HPP_
