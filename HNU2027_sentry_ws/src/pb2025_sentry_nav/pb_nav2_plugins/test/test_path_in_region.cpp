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

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "gtest/gtest.h"
#include "pb_nav2_plugins/bt_nodes/is_path_in_region.hpp"

namespace
{

class PathRegion : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("IsPathInRegion.region_ids", std::vector<std::string>{"entry", "other"}),
       rclcpp::Parameter(
         "IsPathInRegion.entry.polygon_xy", std::vector<double>{-2, -1, 2, -1, 2, 1, -2, 1}),
       rclcpp::Parameter(
         "IsPathInRegion.other.polygon_xy", std::vector<double>{8, -1, 12, -1, 12, 1, 8, 1})});
    node_ = std::make_shared<rclcpp::Node>("path_region_test", options);
    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node", node_);
    factory_.registerNodeType<pb_nav2_plugins::IsPathInRegion>("IsPathInRegion");
    tree_ = factory_.createTreeFromText(
      "<root main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">"
      "<IsPathInRegion path=\"{path}\"/></BehaviorTree></root>",
      blackboard_);
  }
  nav_msgs::msg::Path path(std::initializer_list<double> coordinates)
  {
    nav_msgs::msg::Path result;
    result.header.frame_id = "map";
    auto it = coordinates.begin();
    while (it != coordinates.end()) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = *it++;
      pose.pose.position.y = *it++;
      result.poses.push_back(pose);
    }
    return result;
  }
  BT::NodeStatus check(const nav_msgs::msg::Path & path)
  {
    blackboard_->set("path", path);
    return tree_.tickRoot();
  }
  rclcpp::Node::SharedPtr node_;
  BT::Blackboard::Ptr blackboard_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
};

TEST_F(PathRegion, AllowsAPathInsideOneRegion)
{
  EXPECT_EQ(check(path({-1, 0, 0, 0.5, 1, 0})), BT::NodeStatus::SUCCESS);
}

TEST_F(PathRegion, AllowsTheOppositeTunnelRegion)
{
  EXPECT_EQ(check(path({9, 0, 10, 0.5, 11, 0})), BT::NodeStatus::SUCCESS);
}

TEST_F(PathRegion, RejectsAPathThatDetoursOutside)
{
  EXPECT_EQ(check(path({-1, 0, 0, 3, 1, 0})), BT::NodeStatus::FAILURE);
}

TEST_F(PathRegion, CannotJoinTwoDisjointRegions)
{
  EXPECT_EQ(check(path({0, 0, 10, 0})), BT::NodeStatus::FAILURE);
}

TEST_F(PathRegion, RejectsEmptyUnknownFrameAndNonfinitePaths)
{
  EXPECT_EQ(check(path({})), BT::NodeStatus::FAILURE);
  auto wrong_frame = path({0, 0});
  wrong_frame.header.frame_id = "odom";
  EXPECT_EQ(check(wrong_frame), BT::NodeStatus::FAILURE);
  EXPECT_EQ(check(path({std::numeric_limits<double>::quiet_NaN(), 0})), BT::NodeStatus::FAILURE);
}

TEST_F(PathRegion, PermitsBoundaryPoints)
{
  EXPECT_EQ(check(path({-2, -1, 2, 1})), BT::NodeStatus::SUCCESS);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
