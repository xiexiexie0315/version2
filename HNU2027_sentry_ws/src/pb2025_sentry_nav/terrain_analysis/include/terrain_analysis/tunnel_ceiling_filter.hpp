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

#ifndef TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_HPP_
#define TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_HPP_

#include <array>
#include <string>
#include <vector>

namespace terrain_analysis {
// Environmental geometry only; no robot dimensions or posture state.
struct CeilingRegion {
  std::string id;
  std::vector<std::array<double, 2>> polygon;
  double min_z;
  double max_z;
};

struct CeilingFilterConfig {
  bool enabled{false};
  std::string frame_id{"map"};
  std::vector<CeilingRegion> regions;
};

class TunnelCeilingFilter {
public:
  static TunnelCeilingFilter fromConfig(const CeilingFilterConfig &config);
  bool excludes(double x, double y, double z) const;
  bool enabled() const { return enabled_; }
  const std::string &frameId() const { return frame_id_; }
  const std::vector<CeilingRegion> &regions() const { return regions_; }

private:
  bool enabled_{false};
  std::string frame_id_;
  std::vector<CeilingRegion> regions_;
};
} // namespace terrain_analysis
#endif // TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_HPP_
