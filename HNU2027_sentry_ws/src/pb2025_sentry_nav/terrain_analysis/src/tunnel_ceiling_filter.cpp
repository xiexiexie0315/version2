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

#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>
#include <yaml-cpp/yaml.h>

namespace terrain_analysis {
namespace {
constexpr double kEpsilon = 1e-9;

double cross(const std::array<double, 2> &a, const std::array<double, 2> &b,
             const std::array<double, 2> &p) {
  return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}

void validate(const CeilingRegion &region) {
  if (region.id.empty() || !std::isfinite(region.min_z) ||
      !std::isfinite(region.max_z) || region.min_z >= region.max_z ||
      region.polygon.size() < 3) {
    throw std::invalid_argument("Invalid ceiling region: " + region.id);
  }
  for (const auto &vertex : region.polygon) {
    if (!std::isfinite(vertex[0]) || !std::isfinite(vertex[1])) {
      throw std::invalid_argument("Non-finite ceiling polygon: " + region.id);
    }
  }
  // Strictly convex, in either winding order. Reject crossed or degenerate
  // polygons.
  int winding = 0;
  const auto n = region.polygon.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto &a = region.polygon[i];
    const auto &b = region.polygon[(i + 1) % n];
    if (std::hypot(b[0] - a[0], b[1] - a[1]) <= kEpsilon) {
      throw std::invalid_argument("Repeated ceiling polygon vertex: " +
                                  region.id);
    }
    for (std::size_t j = 0; j < n; ++j) {
      if (j == i || j == (i + 1) % n) {
        continue;
      }
      const double side = cross(a, b, region.polygon[j]);
      if (std::abs(side) <= kEpsilon) {
        throw std::invalid_argument("Degenerate ceiling polygon: " + region.id);
      }
      const int sign = side > 0.0 ? 1 : -1;
      if (winding != 0 && winding != sign) {
        throw std::invalid_argument("Ceiling polygon must be convex: " +
                                    region.id);
      }
      winding = sign;
    }
  }
}

bool contains(const CeilingRegion &region, double x, double y) {
  const std::array<double, 2> point{{x, y}};
  bool positive = false;
  bool negative = false;
  for (std::size_t i = 0; i < region.polygon.size(); ++i) {
    const auto side =
        cross(region.polygon[i],
              region.polygon[(i + 1) % region.polygon.size()], point);
    positive = positive || side > kEpsilon;
    negative = negative || side < -kEpsilon;
    if (positive && negative) {
      return false;
    }
  }
  return true;
}
} // namespace

TunnelCeilingFilter TunnelCeilingFilter::fromFile(const std::string &path) {
  TunnelCeilingFilter result;
  if (path.empty()) {
    return result;
  }
  const auto document = YAML::LoadFile(path);
  result.frame_id_ = document["frame_id"].as<std::string>();
  if (result.frame_id_.empty() || result.frame_id_.front() == '/' ||
      result.frame_id_.find_first_of(" \t\r\n") != std::string::npos) {
    throw std::invalid_argument(
        "frame_id must be a nonempty TF frame without a leading slash");
  }
  result.enabled_ = document["ceiling_filter"]["enabled"].as<bool>();
  const auto tunnels = document["tunnels"];
  if (!tunnels || !tunnels.IsSequence()) {
    throw std::invalid_argument("tunnels must be a sequence");
  }
  std::set<std::string> ids;
  for (const auto &tunnel : tunnels) {
    CeilingRegion region;
    region.id = tunnel["id"].as<std::string>();
    const auto ceiling = tunnel["ceiling"];
    region.min_z = ceiling["min_z"].as<double>();
    region.max_z = ceiling["max_z"].as<double>();
    const auto polygon = ceiling["polygon"];
    if (!polygon || !polygon.IsSequence()) {
      throw std::invalid_argument("ceiling.polygon must be a sequence: " +
                                  region.id);
    }
    for (const auto &vertex : polygon) {
      if (!vertex.IsSequence() || vertex.size() != 2) {
        throw std::invalid_argument(
            "Ceiling polygon vertices must be [x, y]: " + region.id);
      }
      region.polygon.push_back(
          {{vertex[0].as<double>(), vertex[1].as<double>()}});
    }
    validate(region);
    if (!ids.insert(region.id).second) {
      throw std::invalid_argument("Duplicate tunnel id: " + region.id);
    }
    result.regions_.push_back(std::move(region));
  }
  if (result.enabled_ && result.regions_.empty()) {
    throw std::invalid_argument(
        "Enabled ceiling filter requires at least one tunnel");
  }
  return result;
}

bool TunnelCeilingFilter::excludes(double x, double y, double z) const {
  if (!enabled_ || !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(z)) {
    return false;
  }
  for (const auto &region : regions_) {
    if (z >= region.min_z && z <= region.max_z && contains(region, x, y)) {
      return true;
    }
  }
  return false;
}
} // namespace terrain_analysis
