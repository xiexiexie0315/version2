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

#include <gtest/gtest.h>

#include "behaviortree_cpp/bt_factory.h"
#include "pb2025_sentry_behavior/plugins/condition/is_game_status.hpp"
#include "pb2025_sentry_behavior/plugins/condition/is_hp_valid.hpp"
#include "pb2025_sentry_behavior/plugins/condition/is_rfid_detected.hpp"
#include "pb2025_sentry_behavior/plugins/condition/is_status_ok.hpp"

namespace pb2025_sentry_behavior
{
class RefereeConditions : public ::testing::Test
{
protected:
  RefereeConditions()
  {
    factory_.registerNodeType<IsHpValidCondition>("IsHpValid");
    factory_.registerNodeType<IsStatusOKCondition>("IsStatusOK");
    factory_.registerNodeType<IsRfidDetectedCondition>("IsRfidDetected");
    factory_.registerNodeType<IsGameStatusCondition>("IsGameStatus");
  }

  BT::NodeStatus tick(const std::string & node)
  {
    auto tree = factory_.createTreeFromText(
      "<root BTCPP_format='4'><BehaviorTree ID='Main'>" + node + "</BehaviorTree></root>",
      blackboard_);
    return tree.tickOnce();
  }

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_ = BT::Blackboard::create();
};

TEST_F(RefereeConditions, MissingHpIsDifferentFromValidZeroHp)
{
  pb_rm_interfaces::msg::GameRobotHP hp;
  hp.hp_valid_mask = 0x0C00;
  blackboard_->set("hp", hp);
  EXPECT_EQ(tick("<IsHpValid key_port='{hp}'/>"), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='0'/>"), BT::NodeStatus::FAILURE);
  hp.hp_valid_mask = 0x0FF0;
  blackboard_->set("hp", hp);
  EXPECT_EQ(tick("<IsHpValid key_port='{hp}'/>"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='200'/>"), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='0'/>"), BT::NodeStatus::SUCCESS);
}

TEST_F(RefereeConditions, OwnSideAndThresholdBoundaries)
{
  pb_rm_interfaces::msg::GameRobotHP hp;
  hp.hp_valid_mask = 0x0F0F;
  hp.red_7_hp = 200;
  hp.blue_7_hp = 0;
  blackboard_->set("hp", hp);
  EXPECT_EQ(tick("<IsHpValid key_port='{hp}'/>"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='200'/>"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='201'/>"), BT::NodeStatus::FAILURE);
  hp.hp_valid_mask = 0x0FF0;
  hp.red_7_hp = 0;
  hp.blue_7_hp = 350;
  blackboard_->set("hp", hp);
  EXPECT_EQ(tick("<IsHpValid key_port='{hp}'/>"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='350'/>"), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tick("<IsStatusOK key_port='{hp}' hp_min='351'/>"), BT::NodeStatus::FAILURE);
}

TEST_F(RefereeConditions, RfidUsesCurrentAreaBits)
{
  const std::pair<const char *, unsigned> areas[] = {
    {"supply_zone", 0},
    {"r_highland_control_zone", 11},
    {"b_highland_control_zone", 12},
    {"central_control_zone", 13}};
  for (const auto & area : areas) {
    pb_rm_interfaces::msg::RfidStatus rfid;
    const auto node = std::string("<IsRfidDetected key_port='{rfid}' ") + area.first + "='true'/>";
    rfid.status = 1u << area.second;
    blackboard_->set("rfid", rfid);
    EXPECT_EQ(tick(node), BT::NodeStatus::SUCCESS);
    rfid.status = 1u << 19;  // The old supply-zone bit must no longer match.
    rfid.status_2 = 0xFFFF;
    blackboard_->set("rfid", rfid);
    EXPECT_EQ(tick(node), BT::NodeStatus::FAILURE);
  }
}

TEST_F(RefereeConditions, GameStageAndRemainingSeconds)
{
  pb_rm_interfaces::msg::GameStatus game;
  game.game_progress = game.RUNNING;
  game.stage_remain_time_s = 300;
  blackboard_->set("game", game);
  const std::string node =
    "<IsGameStatus key_port='{game}' expected_game_progress='4' "
    "min_remain_time='100' max_remain_time='420'/>";
  EXPECT_EQ(tick(node), BT::NodeStatus::SUCCESS);
  game.game_progress = game.COUNT_DOWN;
  blackboard_->set("game", game);
  EXPECT_EQ(tick(node), BT::NodeStatus::FAILURE);
  game.game_progress = game.RUNNING;
  game.stage_remain_time_s = 421;
  blackboard_->set("game", game);
  EXPECT_EQ(tick(node), BT::NodeStatus::FAILURE);
}
}  // namespace pb2025_sentry_behavior
