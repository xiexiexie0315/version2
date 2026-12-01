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

#include "rmoss_gz_base/gz_fold_actuator.hpp"

#include <cmath>
#include <memory>
#include <string>

#include "ignition/msgs/double.pb.h"

namespace rmoss_gz_base
{

IgnFoldActuator::IgnFoldActuator(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<ignition::transport::Node> gz_node,
  const std::string & gz_fold_topic)
: node_(node), gz_node_(gz_node)
{
  gz_fold_pub_ = gz_node_->Advertise<ignition::msgs::Double>(gz_fold_topic);
}

void IgnFoldActuator::set(const double & velocity)
{
  if (!enable_) {
    return;
  }
  ignition::msgs::Double message;
  message.set_data(std::isfinite(velocity) ? velocity : 0.0);
  gz_fold_pub_.Publish(message);
}

void IgnFoldActuator::enable(bool enable)
{
  if (enable_ && !enable) {
    set(0.0);
  }
  enable_ = enable;
}

}  // namespace rmoss_gz_base
