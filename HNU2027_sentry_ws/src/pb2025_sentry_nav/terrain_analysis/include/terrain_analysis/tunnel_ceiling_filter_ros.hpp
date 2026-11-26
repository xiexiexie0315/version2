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

#ifndef TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_ROS_HPP_
#define TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_ROS_HPP_

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "terrain_analysis/tunnel_ceiling_filter.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <memory>

namespace terrain_analysis {
// Shared by near/far terrain nodes; transforms only for matching, not for
// output.
class TunnelCeilingFilterRos {
public:
  explicit TunnelCeilingFilterRos(const rclcpp::Node::SharedPtr &node);
  std::size_t filter(pcl::PointCloud<pcl::PointXYZI> &cloud,
                     const std_msgs::msg::Header &header);

private:
  rclcpp::Node::SharedPtr node_;
  TunnelCeilingFilter filter_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
};
} // namespace terrain_analysis
#endif // TERRAIN_ANALYSIS__TUNNEL_CEILING_FILTER_ROS_HPP_
