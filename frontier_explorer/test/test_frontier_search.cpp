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

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "frontier_explorer/frontier_search.hpp"

using frontier_explorer::CellState;
using frontier_explorer::Frontier;
using frontier_explorer::FrontierSearchParams;
using frontier_explorer::GoalConstraints;
using frontier_explorer::GridMap;
using frontier_explorer::Point2D;
using frontier_explorer::classify;
using frontier_explorer::countUnknownInRadius;
using frontier_explorer::findFrontiers;
using frontier_explorer::pickGoal;
using frontier_explorer::pointInPolygon;

namespace
{

constexpr int8_t kUnknown = -1;
constexpr int8_t kFree = 0;
constexpr int8_t kWall = 100;

/// A width x height grid filled with `fill`, 1 m cells, origin at (0, 0).
GridMap makeGrid(unsigned int width, unsigned int height, int8_t fill)
{
  GridMap map;
  map.width = width;
  map.height = height;
  map.resolution = 1.0;
  map.data.assign(static_cast<std::size_t>(width) * height, fill);
  return map;
}

void fillRect(
  GridMap & map, unsigned int x0, unsigned int y0, unsigned int x1, unsigned int y1,
  int8_t v)
{
  for (unsigned int y = y0; y <= y1; ++y) {
    for (unsigned int x = x0; x <= x1; ++x) {
      map.data[map.index(x, y)] = v;
    }
  }
}

}  // namespace

TEST(GridMap, WorldToMapAndBack)
{
  GridMap map = makeGrid(10, 5, kFree);
  map.resolution = 0.5;
  map.origin_x = -1.0;
  map.origin_y = 2.0;

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(map.worldToMap(0.3, 3.1, mx, my));
  EXPECT_EQ(mx, 2u);
  EXPECT_EQ(my, 2u);

  const Point2D centre = map.mapToWorld(mx, my);
  EXPECT_DOUBLE_EQ(centre.x, 0.25);
  EXPECT_DOUBLE_EQ(centre.y, 3.25);
}

TEST(GridMap, WorldToMapRejectsOutside)
{
  GridMap map = makeGrid(10, 10, kFree);
  unsigned int mx = 0;
  unsigned int my = 0;
  EXPECT_FALSE(map.worldToMap(-0.1, 5.0, mx, my));
  EXPECT_FALSE(map.worldToMap(5.0, 10.0, mx, my));
  EXPECT_TRUE(map.worldToMap(9.99, 9.99, mx, my));
}

TEST(Classify, Thresholds)
{
  EXPECT_EQ(classify(-1, 25), CellState::kUnknown);
  EXPECT_EQ(classify(0, 25), CellState::kFree);
  EXPECT_EQ(classify(25, 25), CellState::kFree);
  EXPECT_EQ(classify(26, 25), CellState::kOccupied);
  EXPECT_EQ(classify(100, 25), CellState::kOccupied);
}

TEST(FindFrontiers, FreeSquareInUnknownGivesOneRing)
{
  // 5x5 free square in the middle of a 20x20 unknown map.
  GridMap map = makeGrid(20, 20, kUnknown);
  fillRect(map, 8, 8, 12, 12, kFree);

  const auto frontiers = findFrontiers(map, Point2D{10.5, 10.5}, FrontierSearchParams{});
  ASSERT_EQ(frontiers.size(), 1u);
  // The ring of border cells of a 5x5 square has 16 cells.
  EXPECT_EQ(frontiers[0].size(), 16u);
  EXPECT_NEAR(frontiers[0].centroid.x, 10.5, 1e-9);
  EXPECT_NEAR(frontiers[0].centroid.y, 10.5, 1e-9);
}

TEST(FindFrontiers, FullyKnownMapHasNoFrontier)
{
  GridMap map = makeGrid(10, 10, kFree);
  fillRect(map, 0, 0, 9, 0, kWall);
  EXPECT_TRUE(findFrontiers(map, Point2D{5.5, 5.5}, FrontierSearchParams{}).empty());
}

TEST(FindFrontiers, WallsSplitFrontiers)
{
  // Corridor along x, closed by walls on top and bottom, unknown at both ends.
  GridMap map = makeGrid(30, 5, kUnknown);
  fillRect(map, 5, 0, 24, 0, kWall);
  fillRect(map, 5, 4, 24, 4, kWall);
  fillRect(map, 5, 1, 24, 3, kFree);

  FrontierSearchParams params;
  params.min_frontier_size = 3;
  const auto frontiers = findFrontiers(map, Point2D{10.5, 2.5}, params);
  ASSERT_EQ(frontiers.size(), 2u);
  // The robot is closer to the left end (x = 5) than to the right end (x = 24).
  EXPECT_LT(frontiers[0].distance, frontiers[1].distance);
  EXPECT_NEAR(frontiers[0].goal.x, 5.5, 1e-9);
  EXPECT_NEAR(frontiers[1].goal.x, 24.5, 1e-9);
}

TEST(FindFrontiers, SmallFrontiersAreFiltered)
{
  GridMap map = makeGrid(30, 5, kUnknown);
  fillRect(map, 5, 0, 24, 0, kWall);
  fillRect(map, 5, 4, 24, 4, kWall);
  fillRect(map, 5, 1, 24, 3, kFree);

  FrontierSearchParams params;
  params.min_frontier_size = 4;  // each end has only 3 frontier cells
  EXPECT_TRUE(findFrontiers(map, Point2D{10.5, 2.5}, params).empty());
}

TEST(FindFrontiers, UnreachableFrontierIsIgnored)
{
  // Two free rooms separated by a full wall; only the robot's room counts.
  GridMap map = makeGrid(30, 10, kUnknown);
  fillRect(map, 1, 1, 12, 8, kFree);
  fillRect(map, 13, 0, 13, 9, kWall);
  fillRect(map, 14, 1, 28, 8, kFree);

  const auto frontiers = findFrontiers(map, Point2D{5.5, 5.5}, FrontierSearchParams{});
  ASSERT_FALSE(frontiers.empty());
  for (const auto & f : frontiers) {
    for (const auto & c : f.cells) {
      EXPECT_LT(c.x, 13.0);
    }
  }
}

TEST(FindFrontiers, RobotOutsideMapGivesNothing)
{
  GridMap map = makeGrid(10, 10, kUnknown);
  fillRect(map, 2, 2, 7, 7, kFree);
  EXPECT_TRUE(findFrontiers(map, Point2D{-5.0, 3.0}, FrontierSearchParams{}).empty());
}

TEST(FindFrontiers, RobotOnUnknownCellStartsFromNearestFreeCell)
{
  GridMap map = makeGrid(20, 20, kUnknown);
  fillRect(map, 8, 8, 12, 12, kFree);
  // (7.5, 10.5) is an unknown cell next to the free square.
  EXPECT_EQ(findFrontiers(map, Point2D{7.5, 10.5}, FrontierSearchParams{}).size(), 1u);
}

/// A frontier along y = 0.5 from x = 0.5 to x = 4.5 (centroid at x = 2.5).
Frontier makeLineFrontier()
{
  Frontier f;
  for (int x = 0; x < 5; ++x) {
    f.cells.push_back(Point2D{x + 0.5, 0.5});
  }
  f.centroid = Point2D{2.5, 0.5};
  return f;
}

TEST(PickGoal, DefaultsToCellNearestCentroid)
{
  GoalConstraints constraints;
  constraints.robot = Point2D{2.5, -10.0};
  const auto goal = pickGoal(makeLineFrontier(), constraints);
  ASSERT_TRUE(goal.has_value());
  EXPECT_DOUBLE_EQ(goal->x, 2.5);
}

TEST(PickGoal, SkipsCellsTooCloseToRobot)
{
  GoalConstraints constraints;
  constraints.robot = Point2D{2.5, 0.5};  // standing on the centroid
  constraints.min_distance = 1.5;
  const auto goal = pickGoal(makeLineFrontier(), constraints);
  ASSERT_TRUE(goal.has_value());
  EXPECT_DOUBLE_EQ(std::abs(goal->x - 2.5), 2.0);

  constraints.min_distance = 10.0;
  EXPECT_FALSE(pickGoal(makeLineFrontier(), constraints).has_value());
}

// --- Goal scoring and filtering helpers -------------------------------------
TEST(InformationGain, CountsOnlyUnknownCellsInsideRadius)
{
  GridMap map = makeGrid(21, 21, kFree);
  fillRect(map, 11, 0, 20, 20, kUnknown);  // right half unknown
  // Expected: the cells of a radius-2 disc around cell (10, 10) that lie in x >= 11.
  const std::size_t count = countUnknownInRadius(map, Point2D{10.5, 10.5}, 2.0);
  std::size_t expected = 0;
  for (int dy = -2; dy <= 2; ++dy) {
    for (int dx = 1; dx <= 2; ++dx) {
      if (dx * dx + dy * dy <= 4) {
        ++expected;
      }
    }
  }
  EXPECT_EQ(count, expected);
  EXPECT_EQ(countUnknownInRadius(map, Point2D{2.5, 2.5}, 2.0), 0u);
}

TEST(Polygon, InsideOutside)
{
  const std::vector<Point2D> square{{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}};
  EXPECT_TRUE(pointInPolygon(Point2D{2.0, 2.0}, square));
  EXPECT_FALSE(pointInPolygon(Point2D{5.0, 2.0}, square));
  EXPECT_FALSE(pointInPolygon(Point2D{-0.1, 3.9}, square));
}

TEST(Polygon, TooFewVerticesMeansNoBoundary)
{
  EXPECT_TRUE(pointInPolygon(Point2D{100.0, -3.0}, {}));
  EXPECT_TRUE(pointInPolygon(Point2D{100.0, -3.0}, {{0.0, 0.0}, {1.0, 1.0}}));
}

TEST(PickGoal, SkipsCellsWithHighCost)
{
  GridMap costmap = makeGrid(5, 1, 0);
  costmap.data = {60, 90, 99, 90, 40};

  GoalConstraints constraints;
  constraints.robot = Point2D{2.5, -10.0};
  constraints.costmap = &costmap;
  constraints.max_cost = 50;
  const auto goal = pickGoal(makeLineFrontier(), constraints);
  ASSERT_TRUE(goal.has_value());
  EXPECT_DOUBLE_EQ(goal->x, 4.5);  // closest cell to the centroid with cost <= 50

  costmap.data = {99, 99, 99, 99, 99};
  EXPECT_FALSE(pickGoal(makeLineFrontier(), constraints).has_value());
}
