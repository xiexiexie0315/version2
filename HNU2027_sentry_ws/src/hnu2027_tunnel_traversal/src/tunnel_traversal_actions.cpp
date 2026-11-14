#include "tunnel_traversal_server.hpp"

namespace hnu2027_tunnel_traversal {
namespace {
class TraversalAction : public BT::StatefulActionNode {
public:
  TraversalAction(const std::string & name, const BT::NodeConfiguration & config,
                  std::function<BT::NodeStatus()> tick)
  : BT::StatefulActionNode(name, config), tick_(std::move(tick)) {}

  BT::NodeStatus onStart() override { return tick_(); }
  BT::NodeStatus onRunning() override { return tick_(); }
  void onHalted() override {}

private:
  std::function<BT::NodeStatus()> tick_;
};
}  // namespace

void register_traversal_actions(
  BT::BehaviorTreeFactory & factory, const TraversalActions & actions)
{
  const auto register_action = [&factory](const char * name, auto tick) {
    factory.registerBuilder<TraversalAction>(name,
      [tick](const std::string & instance, const BT::NodeConfiguration & config) {
        return std::make_unique<TraversalAction>(instance, config, tick);
      });
  };
  register_action("NavigateToStaging", actions.navigate_to_staging);
  register_action("FoldAndWait", actions.fold_and_wait);
  register_action("AlignToTunnel", actions.align_to_tunnel);
  register_action("DriveThroughTunnel", actions.drive_through_tunnel);
  register_action("UnfoldAndWait", actions.unfold_and_wait);
  register_action("ResumeNavigation", actions.resume_navigation);
}

BT::NodeStatus Mission::navigate_to_staging(){
   if(nav_failed_ || steady()-phase_started_>60)return fail("approach_navigation_failed");
   if(!nav_done_){
     navigation(staging_x(),center_y_);
     return BT::NodeStatus::RUNNING;
   }
   if(std::hypot(x_-staging_x(),y_-center_y_)>0.12)return fail("staging_pose_mismatch");
   nav_velocity_at_=-1e9;
   return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Mission::posture_wait(Phase target,bool fold,double seconds){
   enter(target,fold?"fold_wait":"unfold_wait");
   fold_requested_=fold;
   return steady()-phase_started_>=seconds?BT::NodeStatus::SUCCESS:BT::NodeStatus::RUNNING;
}

BT::NodeStatus Mission::align_to_tunnel(){
   enter(Phase::kAlign,"align");
   if(steady()-phase_started_>20)return fail("alignment_timeout");
   if(!observed()){
     const double error=wrap(heading()-yaw_);
     if(near_entry_side() && std::abs(error)>0.025)
       action_velocity_.angular.z=bounded(0.8*error,0.3);
   }else if(std::abs(heading_error())<=0.025 && std::abs(lateral_error())<=0.012){
     return BT::NodeStatus::SUCCESS;
   }else{
     drive_in_tunnel(action_velocity_,false);
   }
   return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Mission::drive_through_tunnel(){
   enter(Phase::kTraverse,"traverse");
   const double time=steady();
   if(beyond_exit() && std::abs(y_-center_y_-direction_*lateral_)<0.08)
     return BT::NodeStatus::SUCCESS;
   if(time-phase_started_>30)return fail("traverse_timeout");
   if(observed()){
     observation_lost_at_=0;
     drive_in_tunnel(action_velocity_,true);
   }else{
     if(observation_lost_at_==0)observation_lost_at_=time;
     if(time-observation_lost_at_>obs_timeout_)return fail("observation_lost");
   }
   return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Mission::resume_navigation(){
   enter(Phase::kComplete,"refreshing_navigation_costmaps");
   if(steady()-handoff_started_at_>8)return fail("navigation_costmap_refresh_timeout");
   if(!navigation_handoff_ready() || !keepout_applied())return BT::NodeStatus::RUNNING;
   return BT::NodeStatus::SUCCESS;
}

}  // namespace hnu2027_tunnel_traversal
