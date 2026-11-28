// Copyright 2026 HNU RoboMaster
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

#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pb_omni_pid_pursuit_controller/omni_pid_pursuit_controller.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace pb_omni_pid_pursuit_controller
{
namespace
{

// A free, in-memory costmap: no map updates, navigation servers or hardware.
class TestCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  TestCostmap() : Costmap2DROS("speed_limit_costmap")
  {
    global_frame_ = "map";
    robot_base_frame_ = "base_link";
    layered_costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    layered_costmap_->resizeMap(120, 120, 0.1, -6.0, -6.0);
    getCostmap()->resetMapToValue(0, 0, 120, 120, nav2_costmap_2d::FREE_SPACE);
  }
};

class SpeedLimitTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    parent_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("speed_limit_controller");
    parent_->declare_parameter("controller_frequency", 20.0);
    parent_->declare_parameter("FollowPath.v_linear_max", 2.5);
    parent_->declare_parameter("FollowPath.v_linear_min", -2.5);
    parent_->declare_parameter("FollowPath.translation_ki", 0.0);
    parent_->declare_parameter("FollowPath.translation_kd", 0.0);
    parent_->declare_parameter("FollowPath.rotation_ki", 0.0);
    parent_->declare_parameter("FollowPath.rotation_kd", 0.0);
    parent_->declare_parameter("FollowPath.enable_rotation", true);
    parent_->declare_parameter("FollowPath.use_rotate_to_heading", false);
    parent_->declare_parameter("FollowPath.use_velocity_scaled_lookahead_dist", false);
    parent_->declare_parameter("FollowPath.lookahead_dist", 1.0);
    parent_->declare_parameter("FollowPath.use_interpolation", false);
    // Static test transforms need no lookup delay.
    parent_->declare_parameter("FollowPath.transform_tolerance", 0.0);
    parent_->declare_parameter("FollowPath.min_approach_linear_velocity", 0.5);
    parent_->declare_parameter("FollowPath.approach_velocity_scaling_dist", 1.0);
    costmap_ = std::make_shared<TestCostmap>();
    tf_ = std::make_shared<tf2_ros::Buffer>(parent_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "base_link";
    transform.transform.rotation.w = 1.0;
    ASSERT_TRUE(tf_->setTransform(transform, "speed_limit_test", true));
    controller_ = std::make_unique<OmniPidPursuitController>();
    controller_->configure(parent_, "FollowPath", tf_, costmap_);
    controller_->activate();
  }

  void TearDown() override
  {
    controller_->deactivate();
    controller_->cleanup();
    controller_.reset();
    tf_listener_.reset();
    tf_.reset();
    costmap_.reset();
    parent_.reset();
  }

  nav_msgs::msg::Path straightPath(double x = 2.0, double y = 0.0, double yaw = 0.0)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped point;
      point.header = path.header;
      point.pose.position.x = x * i / 20.0;
      point.pose.position.y = y * i / 20.0;
      point.pose.orientation.z = std::sin(yaw / 2.0);
      point.pose.orientation.w = std::cos(yaw / 2.0);
      path.poses.push_back(point);
    }
    return path;
  }

  geometry_msgs::msg::Twist command(const nav_msgs::msg::Path & path)
  {
    controller_->setPlan(path);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.orientation.w = 1.0;
    return controller_->computeVelocityCommands(pose, geometry_msgs::msg::Twist(), nullptr).twist;
  }

  double speed(const geometry_msgs::msg::Twist & twist)
  {
    return std::hypot(twist.linear.x, twist.linear.y);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr parent_;
  std::shared_ptr<TestCostmap> costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<OmniPidPursuitController> controller_;
};

TEST_F(SpeedLimitTest, DefaultAndExplicitNoLimitPreserveNormalCommands)
{
  const auto path = straightPath();
  const auto normal = command(path);
  EXPECT_NEAR(speed(normal), 2.5, 1e-9);
  controller_->setSpeedLimit(0.0, false);
  const auto unchanged = command(path);
  EXPECT_NEAR(unchanged.linear.x, normal.linear.x, 1e-9);
  EXPECT_NEAR(unchanged.linear.y, normal.linear.y, 1e-9);
  EXPECT_DOUBLE_EQ(parent_->get_parameter("FollowPath.v_linear_max").as_double(), 2.5);
}

TEST_F(SpeedLimitTest, AbsoluteLimitBoundsResultantSpeedAndPreservesDirection)
{
  controller_->setSpeedLimit(0.3, false);
  for (const auto & target : std::vector<std::pair<double, double>>{
         {2.0, 0.0}, {0.0, 2.0}, {2.0, 2.0}, {-2.0, 0.0}, {0.0, -2.0}, {-2.0, -2.0}}) {
    SCOPED_TRACE(::testing::Message() << target.first << ", " << target.second);
    const auto twist = command(straightPath(target.first, target.second));
    EXPECT_NEAR(speed(twist), 0.3, 1e-9);
    const double length = std::hypot(target.first, target.second);
    EXPECT_NEAR(twist.linear.x, 0.3 * target.first / length, 1e-9);
    EXPECT_NEAR(twist.linear.y, 0.3 * target.second / length, 1e-9);
  }
}

TEST_F(SpeedLimitTest, PercentageUsesNormalMaximumWithoutCompounding)
{
  controller_->setSpeedLimit(20.0, true);
  EXPECT_NEAR(speed(command(straightPath())), 0.5, 1e-9);
  controller_->setSpeedLimit(10.0, true);
  EXPECT_NEAR(speed(command(straightPath())), 0.25, 1e-9);
  controller_->setSpeedLimit(100.0, true);
  EXPECT_NEAR(speed(command(straightPath())), 2.5, 1e-9);
}

TEST_F(SpeedLimitTest, PercentageFollowsUpdatedNormalMaximum)
{
  controller_->setSpeedLimit(20.0, true);
  EXPECT_NEAR(speed(command(straightPath())), 0.5, 1e-9);
  ASSERT_TRUE(parent_->set_parameter(rclcpp::Parameter("FollowPath.v_linear_max", 2.0)).successful);
  EXPECT_NEAR(speed(command(straightPath())), 0.4, 1e-9);
}

TEST_F(SpeedLimitTest, ZeroRestoresNormalSpeedInEitherMode)
{
  const double normal = speed(command(straightPath()));
  for (const bool percentage : {false, true}) {
    controller_->setSpeedLimit(0.3, false);
    EXPECT_NEAR(speed(command(straightPath())), 0.3, 1e-9);
    controller_->setSpeedLimit(0.0, percentage);
    EXPECT_NEAR(speed(command(straightPath())), normal, 1e-9);
  }
}

TEST_F(SpeedLimitTest, LimitNeverRaisesASlowerCommand)
{
  const auto path = straightPath(0.05);
  const auto normal = command(path);
  ASSERT_GT(speed(normal), 0.0);
  ASSERT_LT(speed(normal), 0.3);
  controller_->setSpeedLimit(0.3, false);
  EXPECT_NEAR(speed(command(path)), speed(normal), 1e-9);
}

TEST_F(SpeedLimitTest, LargeAbsoluteLimitDoesNotIncreaseNormalSpeed)
{
  const double normal = speed(command(straightPath()));
  controller_->setSpeedLimit(20.0, false);
  EXPECT_NEAR(speed(command(straightPath())), normal, 1e-9);
}

TEST_F(SpeedLimitTest, InvalidRequestsKeepPreviousLimit)
{
  controller_->setSpeedLimit(0.3, false);
  for (const auto & request : std::vector<std::pair<double, bool>>{
         {-1.0, false},
         {-1.0, true},
         {101.0, true},
         {std::numeric_limits<double>::quiet_NaN(), false},
         {std::numeric_limits<double>::quiet_NaN(), true},
         {std::numeric_limits<double>::infinity(), false},
         {std::numeric_limits<double>::infinity(), true},
         {-std::numeric_limits<double>::infinity(), false}}) {
    controller_->setSpeedLimit(request.first, request.second);
    EXPECT_NEAR(speed(command(straightPath())), 0.3, 1e-9);
  }
}

TEST_F(SpeedLimitTest, ReplacingPathKeepsLimit)
{
  controller_->setSpeedLimit(0.3, false);
  EXPECT_NEAR(speed(command(straightPath())), 0.3, 1e-9);
  EXPECT_NEAR(speed(command(straightPath(0.0, 2.0))), 0.3, 1e-9);
}

TEST_F(SpeedLimitTest, LimitDoesNotChangeAngularCommand)
{
  const auto path = straightPath(2.0, 0.0, 0.4);
  const auto normal = command(path);
  ASSERT_GT(std::abs(normal.angular.z), 0.1);
  controller_->setSpeedLimit(0.3, false);
  const auto limited = command(path);
  EXPECT_NEAR(speed(limited), 0.3, 1e-9);
  EXPECT_NEAR(limited.angular.z, normal.angular.z, 1e-9);
}

TEST_F(SpeedLimitTest, CollisionStillFailsAndDoesNotClearLimit)
{
  controller_->setSpeedLimit(0.3, false);
  costmap_->getCostmap()->resetMapToValue(0, 0, 120, 120, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_THROW(command(straightPath()), nav2_core::PlannerException);
  costmap_->getCostmap()->resetMapToValue(0, 0, 120, 120, nav2_costmap_2d::FREE_SPACE);
  EXPECT_NEAR(speed(command(straightPath())), 0.3, 1e-9);
}

TEST_F(SpeedLimitTest, CurvatureAndApproachConstraintsCannotExceedLimit)
{
  // Warm up the original curvature history on a straight path first.
  command(straightPath());
  auto path = straightPath();
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const double angle = 1.5 * i / (path.poses.size() - 1);
    path.poses[i].pose.position.x = std::sin(angle);
    path.poses[i].pose.position.y = 1.0 - std::cos(angle);
  }
  controller_->setSpeedLimit(0.3, false);
  for (int i = 0; i < 5; ++i) {
    EXPECT_LE(speed(command(path)), 0.3 + 1e-9);
  }
  EXPECT_LE(speed(command(straightPath(0.2))), 0.3 + 1e-9);
}

}  // namespace
}  // namespace pb_omni_pid_pursuit_controller
