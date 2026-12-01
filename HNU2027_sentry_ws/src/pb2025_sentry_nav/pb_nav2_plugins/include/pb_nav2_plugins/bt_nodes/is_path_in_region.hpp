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

#ifndef PB_NAV2_PLUGINS__BT_NODES__IS_PATH_IN_REGION_HPP_
#define PB_NAV2_PLUGINS__BT_NODES__IS_PATH_IN_REGION_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp_v3/condition_node.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_nav2_plugins
{

class IsPathInRegion : public BT::ConditionNode
{
public:
  IsPathInRegion(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::vector<std::vector<double>> regions_;
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__BT_NODES__IS_PATH_IN_REGION_HPP_
