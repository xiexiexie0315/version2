// Copyright 2025 Lihan Chen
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

#include "pb_nav2_plugins/bt_nodes/is_path_in_region.hpp"

#include <cmath>
#include <stdexcept>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_util/node_utils.hpp"

namespace pb_nav2_plugins
{

IsPathInRegion::IsPathInRegion(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
  const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  std::vector<std::string> ids;
  nav2_util::declare_parameter_if_not_declared(
    node, "IsPathInRegion.region_ids", rclcpp::ParameterValue(std::vector<std::string>{}));
  node->get_parameter("IsPathInRegion.region_ids", ids);
  if (ids.empty()) {
    throw std::invalid_argument("IsPathInRegion.region_ids must not be empty");
  }
  for (const auto & id : ids) {
    const auto parameter = "IsPathInRegion." + id + ".polygon_xy";
    nav2_util::declare_parameter_if_not_declared(
      node, parameter, rclcpp::ParameterValue(std::vector<double>{}));
    auto polygon = node->get_parameter(parameter).as_double_array();
    if (polygon.size() < 6 || polygon.size() % 2 != 0) {
      throw std::invalid_argument(parameter + " requires at least three XY vertices");
    }
    double area = 0;
    for (size_t i = 0; i < polygon.size(); i += 2) {
      const auto j = (i + 2) % polygon.size();
      if (!std::isfinite(polygon[i]) || !std::isfinite(polygon[i + 1])) {
        throw std::invalid_argument(parameter + " must contain finite coordinates");
      }
      area += polygon[i] * polygon[j + 1] - polygon[j] * polygon[i + 1];
    }
    if (std::abs(area) < 1e-8) {
      throw std::invalid_argument(parameter + " has zero area");
    }
    // Convex regions make endpoint checks sufficient for every path segment.
    for (size_t i = 0; i < polygon.size(); i += 2) {
      const auto j = (i + 2) % polygon.size();
      const auto dx = polygon[j] - polygon[i];
      const auto dy = polygon[j + 1] - polygon[i + 1];
      if (std::hypot(dx, dy) < 1e-8) {
        throw std::invalid_argument(parameter + " has duplicate vertices");
      }
      for (size_t k = 0; k < polygon.size(); k += 2) {
        const auto cross = dx * (polygon[k + 1] - polygon[i + 1]) - dy * (polygon[k] - polygon[i]);
        if (cross * area < -1e-8) {
          throw std::invalid_argument(parameter + " must be convex and ordered");
        }
      }
    }
    regions_.push_back(polygon);
  }
}

BT::PortsList IsPathInRegion::providedPorts()
{
  return {BT::InputPort<nav_msgs::msg::Path>("path", "Planned path in map frame")};
}

BT::NodeStatus IsPathInRegion::tick()
{
  nav_msgs::msg::Path path;
  if (!getInput("path", path) || path.header.frame_id != "map" || path.poses.empty()) {
    return BT::NodeStatus::FAILURE;
  }
  for (const auto & polygon : regions_) {
    bool inside = true;
    for (const auto & pose : path.poses) {
      const auto & point = pose.pose.position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        return BT::NodeStatus::FAILURE;
      }
      bool positive = false, negative = false;
      for (size_t i = 0; i < polygon.size(); i += 2) {
        const auto j = (i + 2) % polygon.size();
        const auto cross = (polygon[j] - polygon[i]) * (point.y - polygon[i + 1]) -
                           (polygon[j + 1] - polygon[i + 1]) * (point.x - polygon[i]);
        positive = positive || cross > 1e-8;
        negative = negative || cross < -1e-8;
      }
      if (positive && negative) {
        inside = false;
        break;
      }
    }
    if (inside) {
      return BT::NodeStatus::SUCCESS;
    }
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace pb_nav2_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb_nav2_plugins::IsPathInRegion>("IsPathInRegion");
}
