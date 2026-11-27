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

#include "terrain_analysis/tunnel_ceiling_filter_ros.hpp"

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace terrain_analysis {
TunnelCeilingFilterRos::TunnelCeilingFilterRos(
    const rclcpp::Node::SharedPtr &node)
    : node_(node) {
  CeilingFilterConfig config;
  config.enabled =
      node->declare_parameter<bool>("ceiling_filter.enabled", false);
  config.frame_id =
      node->declare_parameter<std::string>("ceiling_filter.frame_id", "map");
  const auto ids = node->declare_parameter<std::vector<std::string>>(
      "ceiling_filter.tunnel_ids", std::vector<std::string>{});
  for (const auto &id : ids) {
    if (id.empty()) {
      throw std::invalid_argument(
          "ceiling_filter.tunnel_ids contains an empty id");
    }
    const std::string prefix = "ceiling_filter." + id + ".";
    const auto xy = node->declare_parameter<std::vector<double>>(
        prefix + "polygon_xy", std::vector<double>{});
    if (xy.size() < 6 || xy.size() % 2 != 0) {
      throw std::invalid_argument(
          prefix + "polygon_xy must contain x,y pairs for at least 3 vertices");
    }
    CeilingRegion region;
    region.id = id;
    for (std::size_t i = 0; i < xy.size(); i += 2) {
      region.polygon.push_back({{xy[i], xy[i + 1]}});
    }
    region.min_z =
        node->declare_parameter(prefix + "min_z",
                                rclcpp::ParameterType::PARAMETER_DOUBLE)
            .get<double>();
    region.max_z =
        node->declare_parameter(prefix + "max_z",
                                rclcpp::ParameterType::PARAMETER_DOUBLE)
            .get<double>();
    config.regions.push_back(std::move(region));
  }
  filter_ = TunnelCeilingFilter::fromConfig(config);
  if (filter_.enabled()) {
    buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);
    RCLCPP_INFO(node_->get_logger(), "Tunnel ceiling filter: %zu regions in %s",
                filter_.regions().size(), filter_.frameId().c_str());
  } else {
    RCLCPP_INFO(
        node_->get_logger(),
        "Tunnel ceiling filter disabled; original terrain input retained");
  }
}

std::size_t
TunnelCeilingFilterRos::filter(pcl::PointCloud<pcl::PointXYZI> &cloud,
                               const std_msgs::msg::Header &header) {
  if (!filter_.enabled() || cloud.empty()) {
    return 0;
  }
  tf2::Transform to_config_frame;
  to_config_frame.setIdentity();
  // A zero stamp would silently request the latest TF, not the scan-time TF.
  if (header.frame_id.empty() ||
      (header.stamp.sec == 0 && header.stamp.nanosec == 0)) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
                         "Ceiling filtering skipped: missing cloud frame or "
                         "timestamp; retaining all points");
    return 0;
  }
  if (header.frame_id != filter_.frameId()) {
    try {
      const auto transform = buffer_->lookupTransform(
          filter_.frameId(), header.frame_id, rclcpp::Time(header.stamp),
          rclcpp::Duration::from_seconds(0.05));
      const auto &q = transform.transform.rotation;
      const auto &p = transform.transform.translation;
      const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {
        throw std::runtime_error("invalid transform");
      }
      tf2::fromMsg(transform.transform, to_config_frame);
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 3000,
          "Ceiling filtering skipped: %s; retaining all points", error.what());
      return 0;
    }
  }
  const auto old_size = cloud.size();
  cloud.points.erase(
      std::remove_if(
          cloud.points.begin(), cloud.points.end(),
          [&](const pcl::PointXYZI &point) {
            const auto mapped =
                to_config_frame * tf2::Vector3(point.x, point.y, point.z);
            return filter_.excludes(mapped.x(), mapped.y(), mapped.z());
          }),
      cloud.points.end());
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());
  cloud.height = 1;
  return old_size - cloud.size();
}
} // namespace terrain_analysis
