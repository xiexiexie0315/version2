#pragma once

#include <functional>
#include "behaviortree_cpp_v3/bt_factory.h"

namespace hnu2027_tunnel_traversal {

struct TraversalActions {
  std::function<BT::NodeStatus()> navigate_to_staging;
  std::function<BT::NodeStatus()> fold_and_wait;
  std::function<BT::NodeStatus()> align_to_tunnel;
  std::function<BT::NodeStatus()> drive_through_tunnel;
  std::function<BT::NodeStatus()> unfold_and_wait;
  std::function<BT::NodeStatus()> resume_navigation;
};

void register_traversal_actions(BT::BehaviorTreeFactory &, const TraversalActions &);

}  // namespace hnu2027_tunnel_traversal
