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
#include <cstdio>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <unistd.h>

namespace {
using terrain_analysis::TunnelCeilingFilter;

class CeilingFilterTest : public ::testing::Test {
protected:
  void SetUp() override {
    char path[] = "/tmp/terrain_ceiling_test_XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) {
      throw std::runtime_error("mkstemp failed");
    }
    close(fd);
    path_ = path;
  }
  void TearDown() override { std::remove(path_.c_str()); }

  TunnelCeilingFilter load(const std::string &yaml) {
    std::ofstream stream(path_);
    stream << yaml;
    stream.close();
    return TunnelCeilingFilter::fromFile(path_);
  }

  TunnelCeilingFilter
  region(const std::string &polygon =
             "[[-2.65,3.11],[-2.35,3.11],[-2.35,3.89],[-2.65,3.89]]",
         const std::string &enabled = "true") {
    return load(
        "frame_id: map\nceiling_filter: {enabled: " + enabled +
        "}\ntunnels:\n"
        "  - id: blue\n    ceiling:\n      min_z: 0.345\n      max_z: 0.375\n"
        "      polygon: " +
        polygon + "\n");
  }
  std::string path_;
};

TEST_F(CeilingFilterTest, EmptyPathPreservesOriginalBehavior) {
  auto filter = TunnelCeilingFilter::fromFile("");
  EXPECT_FALSE(filter.enabled());
  EXPECT_FALSE(filter.excludes(-2.5, 3.5, 0.36));
}

TEST_F(CeilingFilterTest, ExplicitDisablePreservesRoof) {
  EXPECT_FALSE(
      region("[[-2.65,3.11],[-2.35,3.11],[-2.35,3.89],[-2.65,3.89]]", "false")
          .excludes(-2.5, 3.5, 0.36));
}

TEST_F(CeilingFilterTest, ExcludesOnlyConfiguredSlab) {
  const auto filter = region();
  EXPECT_TRUE(filter.excludes(-2.5, 3.5, 0.35));
  EXPECT_TRUE(filter.excludes(-2.5, 3.5, 0.36));
  EXPECT_TRUE(filter.excludes(-2.5, 3.5, 0.37));
  EXPECT_FALSE(filter.excludes(2.5, -3.5, 0.36));
}

TEST_F(CeilingFilterTest, RetainsFloorAndLowObjectsInsideTunnel) {
  const auto filter = region();
  for (const auto z : {0.1005, 0.18, 0.24, 0.32, 0.344}) {
    EXPECT_FALSE(filter.excludes(-2.5, 3.5, z)) << z;
  }
}

TEST_F(CeilingFilterTest, RetainsSidewallsAndUnrelatedOverheadObjects) {
  const auto filter = region();
  EXPECT_FALSE(filter.excludes(-2.5, 3.90, 0.36));
  EXPECT_FALSE(filter.excludes(-2.5, 3.10, 0.36));
  EXPECT_FALSE(filter.excludes(-2.66, 3.5, 0.36));
  EXPECT_FALSE(filter.excludes(-2.34, 3.5, 0.36));
  EXPECT_FALSE(filter.excludes(-2.5, 3.5, 0.40));
}

TEST_F(CeilingFilterTest, HandlesClosedBoundaries) {
  const auto filter = region();
  EXPECT_TRUE(filter.excludes(-2.65, 3.11, 0.345));
  EXPECT_TRUE(filter.excludes(-2.35, 3.89, 0.375));
  EXPECT_FALSE(filter.excludes(-2.5, 3.5, 0.37501));
}

TEST_F(CeilingFilterTest, ClockwisePolygonAlsoWorks) {
  const auto filter =
      region("[[-2.65,3.89],[-2.35,3.89],[-2.35,3.11],[-2.65,3.11]]");
  EXPECT_TRUE(filter.excludes(-2.5, 3.5, 0.36));
  EXPECT_FALSE(filter.excludes(0, 0, 0.36));
}

TEST_F(CeilingFilterTest, RotatedRegionDoesNotBecomeAnAxisAlignedBox) {
  const auto filter = region("[[0,1],[1,0],[0,-1],[-1,0]]");
  EXPECT_TRUE(filter.excludes(0.2, 0.2, 0.36));
  EXPECT_FALSE(filter.excludes(0.9, 0.9, 0.36));
}

TEST_F(CeilingFilterTest, NonFinitePointsAreNotExempted) {
  const auto filter = region();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(filter.excludes(nan, 3.5, 0.36));
  EXPECT_FALSE(filter.excludes(-2.5, nan, 0.36));
  EXPECT_FALSE(filter.excludes(-2.5, 3.5, nan));
}

TEST_F(CeilingFilterTest, InvalidGeometryIsRejected) {
  for (const auto polygon :
       {"[[0,0],[1,1],[0,1],[1,0]]", "[[0,0],[1,0],[0.5,0.2],[1,1],[0,1]]",
        "[[0,0],[1,0],[2,0]]", "[[0,0],[1,0],[1,0],[0,1]]", "[[0,0],[1,0]]",
        "[[0,0],[1,0],[.nan,1]]"}) {
    EXPECT_THROW(region(polygon), std::exception) << polygon;
  }
}

TEST_F(CeilingFilterTest, InvalidConfigurationIsRejected) {
  for (const auto yaml :
       {"frame_id: ''\nceiling_filter: {enabled: true}\ntunnels: []",
        "frame_id: /map\nceiling_filter: {enabled: true}\ntunnels: []",
        "frame_id: map\nceiling_filter: {enabled: true}\ntunnels: []",
        "frame_id: map\nceiling_filter: {enabled: true}\ntunnels: {}",
        "frame_id: map\nceiling_filter: {enabled: true}\ntunnels:\n"
        "  - id: bad\n    ceiling: {min_z: 1, max_z: 0, polygon: "
        "[[0,0],[1,0],[0,1]]}",
        "frame_id: map\nceiling_filter: {enabled: true}\ntunnels:\n"
        "  - id: bad\n    ceiling: {min_z: 0, max_z: .inf, polygon: "
        "[[0,0],[1,0],[0,1]]}"}) {
    EXPECT_THROW(load(yaml), std::exception) << yaml;
  }
}

TEST_F(CeilingFilterTest, DuplicateTunnelIdsAreRejected) {
  EXPECT_THROW(load("frame_id: map\nceiling_filter: {enabled: true}\ntunnels:\n"
                    "  - id: same\n    ceiling: {min_z: 0.3, max_z: 0.4, "
                    "polygon: [[0,0],[1,0],[0,1]]}\n"
                    "  - id: same\n    ceiling: {min_z: 0.3, max_z: 0.4, "
                    "polygon: [[2,2],[3,2],[2,3]]}"),
               std::exception);
}
} // namespace
