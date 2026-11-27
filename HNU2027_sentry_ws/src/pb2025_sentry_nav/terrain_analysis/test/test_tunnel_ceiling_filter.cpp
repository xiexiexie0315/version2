// Copyright 2026 HNU Robotics Team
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

#include "terrain_analysis/tunnel_ceiling_filter.hpp"

#include "gtest/gtest.h"
#include <limits>
#include <stdexcept>

namespace {
using terrain_analysis::CeilingFilterConfig;
using terrain_analysis::CeilingRegion;
using terrain_analysis::TunnelCeilingFilter;
using Point = std::array<double, 2>;
using Polygon = std::vector<Point>;

CeilingFilterConfig configuration() {
  CeilingFilterConfig result;
  result.enabled = true;
  result.regions.push_back(
      {"own_tunnel",
       {{-2.65, 3.11}, {-2.35, 3.11}, {-2.35, 3.89}, {-2.65, 3.89}},
       0.345,
       0.375});
  return result;
}

TunnelCeilingFilter
filter(const CeilingFilterConfig &config = configuration()) {
  return TunnelCeilingFilter::fromConfig(config);
}

TEST(CeilingFilter, DefaultsPreserveOriginalBehavior) {
  const auto result = filter(CeilingFilterConfig{});
  EXPECT_FALSE(result.enabled());
  EXPECT_FALSE(result.excludes(-2.5, 3.5, 0.36));
}

TEST(CeilingFilter, ExplicitDisablePreservesRoof) {
  auto config = configuration();
  config.enabled = false;
  EXPECT_FALSE(filter(config).excludes(-2.5, 3.5, 0.36));
}

TEST(CeilingFilter, ExcludesOnlyConfiguredSlab) {
  const auto result = filter();
  for (double z : {0.35, 0.36, 0.37}) {
    EXPECT_TRUE(result.excludes(-2.5, 3.5, z));
  }
  EXPECT_FALSE(result.excludes(2.5, -3.5, 0.36));
}

TEST(CeilingFilter, RetainsFloorAndLowObjectsInsideTunnel) {
  const auto result = filter();
  for (double z : {0.1005, 0.18, 0.24, 0.32, 0.344}) {
    EXPECT_FALSE(result.excludes(-2.5, 3.5, z)) << z;
  }
}

TEST(CeilingFilter, RetainsSidewallsAndUnrelatedOverheadObjects) {
  const auto result = filter();
  EXPECT_FALSE(result.excludes(-2.5, 3.90, 0.36));
  EXPECT_FALSE(result.excludes(-2.5, 3.10, 0.36));
  EXPECT_FALSE(result.excludes(-2.66, 3.5, 0.36));
  EXPECT_FALSE(result.excludes(-2.34, 3.5, 0.36));
  EXPECT_FALSE(result.excludes(-2.5, 3.5, 0.40));
}

TEST(CeilingFilter, HandlesClosedBoundaries) {
  const auto result = filter();
  EXPECT_TRUE(result.excludes(-2.65, 3.11, 0.345));
  EXPECT_TRUE(result.excludes(-2.35, 3.89, 0.375));
  EXPECT_FALSE(result.excludes(-2.5, 3.5, 0.37501));
}

TEST(CeilingFilter, ClockwisePolygonAlsoWorks) {
  auto config = configuration();
  config.regions[0].polygon = {
      {-2.65, 3.89}, {-2.35, 3.89}, {-2.35, 3.11}, {-2.65, 3.11}};
  EXPECT_TRUE(filter(config).excludes(-2.5, 3.5, 0.36));
  EXPECT_FALSE(filter(config).excludes(0, 0, 0.36));
}

TEST(CeilingFilter, RotatedRegionDoesNotBecomeAnAxisAlignedBox) {
  auto config = configuration();
  config.regions[0].polygon = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};
  EXPECT_TRUE(filter(config).excludes(0.2, 0.2, 0.36));
  EXPECT_FALSE(filter(config).excludes(0.9, 0.9, 0.36));
}

TEST(CeilingFilter, NonFinitePointsAreNotExempted) {
  const auto result = filter();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(result.excludes(nan, 3.5, 0.36));
  EXPECT_FALSE(result.excludes(-2.5, nan, 0.36));
  EXPECT_FALSE(result.excludes(-2.5, 3.5, nan));
}

TEST(CeilingFilter, InvalidGeometryIsRejected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto &polygon :
       std::vector<Polygon>{{{0, 0}, {1, 1}, {0, 1}, {1, 0}},
                            {{0, 0}, {1, 0}, {0.5, 0.2}, {1, 1}, {0, 1}},
                            {{0, 0}, {1, 0}, {2, 0}},
                            {{0, 0}, {1, 0}, {1, 0}, {0, 1}},
                            {{0, 0}, {1, 0}},
                            {{0, 0}, {1, 0}, {nan, 1}}}) {
    auto config = configuration();
    config.regions[0].polygon = polygon;
    EXPECT_THROW(filter(config), std::invalid_argument);
  }
}

TEST(CeilingFilter, InvalidConfigurationIsRejected) {
  for (const auto &frame : {"", "/map", "bad frame"}) {
    auto config = configuration();
    config.frame_id = frame;
    EXPECT_THROW(filter(config), std::invalid_argument);
  }
  auto config = configuration();
  config.regions.clear();
  EXPECT_THROW(filter(config), std::invalid_argument);
  config = configuration();
  config.regions[0].min_z = 1.0;
  EXPECT_THROW(filter(config), std::invalid_argument);
  config = configuration();
  config.regions[0].max_z = std::numeric_limits<double>::infinity();
  EXPECT_THROW(filter(config), std::invalid_argument);
}

TEST(CeilingFilter, DuplicateTunnelIdsAreRejected) {
  auto config = configuration();
  config.regions.push_back(config.regions[0]);
  EXPECT_THROW(filter(config), std::invalid_argument);
}
} // namespace
