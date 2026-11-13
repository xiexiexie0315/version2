#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap_filter_info.hpp"
#include "tf2/LinearMath/Transform.h"
#include "hnu_sentry_interfaces/msg/motion_control_command.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "hnu_sentry_interfaces/action/traverse_tunnel.hpp"
#include "hnu_sentry_interfaces/msg/traverse_control.hpp"
#include "hnu_sentry_interfaces/msg/lower_controller_state.hpp"
#include "hnu_sentry_interfaces/msg/tunnel_observation.hpp"
#include "hnu_tunnel_core/traverse_state_machine.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
namespace {
using Phase=hnu_tunnel_core::TraversePhase;
using Nav=nav2_msgs::action::NavigateToPose;
using Traverse=hnu_sentry_interfaces::action::TraverseTunnel;
using State=hnu_sentry_interfaces::msg::LowerControllerState;
using Observation=hnu_sentry_interfaces::msg::TunnelObservation;
using Grid=nav_msgs::msg::OccupancyGrid;
using FilterInfo=nav2_msgs::msg::CostmapFilterInfo;
using Command=hnu_sentry_interfaces::msg::MotionControlCommand;
using Request=hnu_sentry_interfaces::msg::TraverseControl;
double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
double bounded(double a,double limit){return std::clamp(a,-limit,limit);}
double steady(){return std::chrono::duration<double>(
  std::chrono::steady_clock::now().time_since_epoch()).count();}
class Mission : public rclcpp::Node {
 public:
 Mission():Node("tunnel_mission"),tf_(get_clock()),listener_(tf_) {
  tunnel_id_=declare_parameter<std::string>("tunnel_id","blue_spawn_tunnel");
  center_x_=declare_parameter("center_x",-2.5);
  center_y_=declare_parameter("center_y",3.5);
  lateral_=declare_parameter("folded_center_offset_y",0.059);
  entry_x_=declare_parameter("entry_x",-3.2);exit_x_=declare_parameter("exit_x",-1.8);
  axis_yaw_=declare_parameter("axis_yaw",0.0);
  keepout_half_length_=declare_parameter("keepout_half_length",0.15);
  keepout_half_width_=declare_parameter("keepout_half_width",0.43);
  outside_half_width_=declare_parameter("outside_half_width",0.90);
  if(!std::isfinite(outside_half_width_) || !std::isfinite(keepout_half_width_) ||
     !std::isfinite(keepout_half_length_) || keepout_half_length_<=0 ||
     keepout_half_width_<=0 || outside_half_width_<=keepout_half_width_)
    throw std::invalid_argument("invalid tunnel keepout dimensions");
  if(!std::isfinite(axis_yaw_) || !(entry_x_<center_x_-keepout_half_length_ && exit_x_>center_x_+keepout_half_length_))
    throw std::invalid_argument("invalid tunnel axis or staging boundaries");
  width_=declare_parameter("folded_width",0.646);height_=declare_parameter("folded_height",0.223);
  obs_timeout_=declare_parameter("observation_timeout",0.5);
  const auto normal=declare_parameter<std::string>("normal_chassis_mode","spin");
  if(normal=="spin")normal_mode_=Command::CHASSIS_SPIN;
  else if(normal=="follow")normal_mode_=Command::CHASSIS_FOLLOW;
  else if(normal=="nav_direct")normal_mode_=Command::CHASSIS_NAV_DIRECT;
  else throw std::invalid_argument("invalid normal_chassis_mode");
  const auto durable=rclcpp::QoS(1).transient_local();
  mask_pub_=create_publisher<Grid>("/tunnel/keepout_mask",durable);
  filter_pub_=create_publisher<FilterInfo>("/tunnel/keepout_info",durable);
  map_sub_=create_subscription<Grid>("/map",durable,[this](Grid::ConstSharedPtr m){
    map_=m;
    keepout_verified_=false;
    keepout_active_=false;
    publish_keepout();
  });
  FilterInfo filter;
  filter.header.frame_id="map";filter.header.stamp=now();
  filter.type=0;filter.filter_mask_topic="/tunnel/keepout_mask";
  filter.multiplier=1.0;
  filter_pub_->publish(filter);
  nav_=rclcpp_action::create_client<Nav>(this,"navigate_to_pose");
  lifecycle_=create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");
  clear_global_=create_client<nav2_msgs::srv::ClearEntireCostmap>("/global_costmap/clear_entirely_global_costmap");
  clear_local_=create_client<nav2_msgs::srv::ClearEntireCostmap>("/local_costmap/clear_entirely_local_costmap");
  scan_sub_=create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m){const auto stamp=rclcpp::Time(m->header.stamp).nanoseconds();
      if(stamp>scan_stamp_){scan_stamp_=stamp;scan_=m;}});
  grid_sub_=create_subscription<nav_msgs::msg::OccupancyGrid>("/global_costmap/costmap",
    rclcpp::QoS(1).transient_local(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){
      grid_stamp_=rclcpp::Time(m->header.stamp).nanoseconds();global_grid_=m;
      keepout_verified_=check_keepout();});

  request_pub_=create_publisher<Request>("/tunnel/control_request",1);
  velocity_pub_=create_publisher<geometry_msgs::msg::TwistStamped>("/tunnel/cmd_vel",1);
  ready_pub_=create_publisher<std_msgs::msg::Bool>("/tunnel/navigation_ready",1);
  status_pub_=create_publisher<std_msgs::msg::String>("/mission/status",10);
  state_sub_=create_subscription<State>("/robot/controller_state",1,[this](State::ConstSharedPtr m){
    const auto stamp=rclcpp::Time(m->header.stamp).nanoseconds();
    if(stamp>state_stamp_){state_=*m;state_at_=steady();state_stamp_=stamp;}
  });
  obs_sub_=create_subscription<Observation>("/tunnel/observation",10,[this](Observation::ConstSharedPtr m){
    // Replayed measurements do not refresh the observation watchdog.
    const int64_t stamp=rclcpp::Time(m->header.stamp).nanoseconds();
    if(stamp>obs_stamp_){observation_=*m;obs_at_=steady();obs_stamp_=stamp;}
  });
  if(declare_parameter("enable_legacy_mission_goal",true)){
    goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/mission/goal",1,
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
      if(active_ || nav_pending_){RCLCPP_WARN(get_logger(),"Mission already active");return;}
      if(m->header.frame_id!="map" || !std::isfinite(m->pose.position.x) ||
         !std::isfinite(m->pose.position.y)){RCLCPP_ERROR(get_logger(),"Goal must be finite in map");return;}
      if(local_x(m->pose.position.x,m->pose.position.y)<=exit_x_){RCLCPP_ERROR(get_logger(),"This entry-to-exit route requires a goal beyond exit");return;}
      final_goal_=*m;has_final_=true;direction_=1;start();
    });
  }
  action_=rclcpp_action::create_server<Traverse>(this,"traverse_tunnel",
    [this](const rclcpp_action::GoalUUID&,std::shared_ptr<const Traverse::Goal> g){
      return (!active_ && !aborted_ && !nav_pending_ && g->tunnel_id==tunnel_id_ &&
              g->direction<=Traverse::Goal::DIRECTION_EXIT_TO_ENTRY) ?
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE:rclcpp_action::GoalResponse::REJECT;},
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Traverse>>){
      cancel_requested_=true;return rclcpp_action::CancelResponse::ACCEPT;},
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Traverse>> handle){
      handle_=handle;has_final_=false;
      direction_=handle->get_goal()->direction==Traverse::Goal::DIRECTION_ENTRY_TO_EXIT?1:-1;
      start();});
  timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{tick();});
 }
 private:
 void phase(Phase p){if(phase_!=p){phase_=p;++request_id_;
   if(p==Phase::kComplete)handoff_started_at_=steady();
 }}
 double staging_x() const {return direction_==1?entry_x_:exit_x_;}
 double destination_x() const {return direction_==1?exit_x_:entry_x_;}
 double heading() const {return direction_==1?0.0:std::acos(-1.0);}
 double folded_y() const {return center_y_+direction_*lateral_;}
 bool beyond_exit() const {return direction_*(x_-destination_x())>=0;}
 bool near_entry_side() const {return direction_*(x_-staging_x())<=0.04;}
 double local_x(double x,double y) const {
   return center_x_+std::cos(axis_yaw_)*(x-center_x_)+std::sin(axis_yaw_)*(y-center_y_);
 }
 double local_y(double x,double y) const {
   return center_y_-std::sin(axis_yaw_)*(x-center_x_)+std::cos(axis_yaw_)*(y-center_y_);
 }
 void finish_action(bool success,bool safe,const std::string & phase_name,const std::string & why){
   if(!handle_)return;
   auto result=std::make_shared<Traverse::Result>();
   result->success=success;result->safe_to_resume_navigation=safe;
   result->terminal_phase=phase_name;result->reason=why;
   if(handle_->is_canceling())handle_->canceled(result);
   else if(success)handle_->succeed(result);
   else handle_->abort(result);
   handle_.reset();
 }
 bool normal_ready() const {
   return state_.valid && steady()-state_at_<0.5 && !state_.fault && !state_.folded &&
     state_.unfolded && state_.stopped && state_.gimbal_ready && outside_tunnel() &&
     state_.chassis_mode==normal_mode_ && state_.accepted_request_id==request_id_;
 }
 void start(){
  if(aborted_ || !locate() || !normal_ready() || !keepout_applied()){
    finish_action(false,false,"rejected","requires_navigation_ready");
    return;
  }
  if(beyond_exit() && !has_final_){
    finish_action(true,true,"complete","already_on_destination_side");
    return;
  }
  if(direction_*(x_-center_x_)>=0 || (!near_entry_side() && !outside_tunnel())){
    finish_action(false,false,"rejected","robot_not_on_configured_entry_side");
    return;
  }
  rerouting_=false;
  recovery_reason_.clear();
  ++clear_generation_;clear_started_=false;clear_count_=0;clear_done_stamp_=0;required_scan_stamp_=0;
  hnu_tunnel_core::TraverseTimeouts t;t.approach_s=60;t.detect_s=12;t.align_s=20;
  t.fold_s=15;t.verify_s=8;t.traverse_s=30;t.unfold_s=15;
  fsm_=std::make_unique<hnu_tunnel_core::TraverseStateMachine>(t);
  cancel_requested_=false;active_=true;aborted_=false;post_=false;finishing_=false;nav_sent_=false;
  nav_done_=false;nav_failed_=false;started_=steady();
  phase(fsm_->start(steady()).phase);reason_="approach";
 }
 bool locate(){
  try{
    auto tr=tf_.lookupTransform("map","base_link",tf2::TimePointZero);
    double age=(now()-rclcpp::Time(tr.header.stamp,get_clock()->get_clock_type())).seconds();
    if(age<0 || age>0.75)return false;
    const auto & p=tr.transform.translation;
    x_=local_x(p.x,p.y);y_=local_y(p.x,p.y);
    auto q=tr.transform.rotation;
    yaw_=wrap(std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))-axis_yaw_);
    return std::isfinite(x_)&&std::isfinite(y_)&&std::isfinite(yaw_);
  }catch(const tf2::TransformException&){return false;}
 }
 void navigation(double x,double y,const geometry_msgs::msg::PoseStamped * original=nullptr){
  if(nav_pending_ || nav_sent_ || !nav_active_ || !nav_->action_server_is_ready())return;
  nav_pending_=true;
  nav_sent_=true;nav_done_=false;nav_failed_=false;
  Nav::Goal goal;goal.pose.header.frame_id="map";goal.pose.header.stamp=now();
  const double dx=x-center_x_,dy=y-center_y_;
  goal.pose.pose.position.x=center_x_+std::cos(axis_yaw_)*dx-std::sin(axis_yaw_)*dy;
  goal.pose.pose.position.y=center_y_+std::sin(axis_yaw_)*dx+std::cos(axis_yaw_)*dy;
  goal.pose.pose.orientation.z=std::sin((axis_yaw_+heading())/2);
  goal.pose.pose.orientation.w=std::cos((axis_yaw_+heading())/2);
  if(original){goal.pose=*original;goal.pose.header.stamp=now();}
  auto epoch=++nav_epoch_;
  rclcpp_action::Client<Nav>::SendGoalOptions opts;
  opts.goal_response_callback=[this,epoch](rclcpp_action::ClientGoalHandle<Nav>::SharedPtr g){
    if(!g)nav_pending_=false;
    if(epoch!=nav_epoch_){if(g)nav_->async_cancel_goal(g);return;}
    nav_handle_=g;if(!g)nav_failed_=true;
  };
  opts.result_callback=[this,epoch](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult& r){
    nav_pending_=false;
    nav_handle_.reset();
    if(epoch!=nav_epoch_)return;
    nav_done_=r.code==rclcpp_action::ResultCode::SUCCEEDED;
    nav_failed_=!nav_done_;
  };
  nav_->async_send_goal(goal,opts);
 }
 void cancel_nav(){
  ++nav_epoch_;
  if(nav_handle_){try{nav_->async_cancel_goal(nav_handle_);}catch(const rclcpp_action::exceptions::UnknownGoalHandleError&){}}
  nav_handle_.reset();nav_sent_=false;
 }
 void abort(const std::string& why){
  if(aborted_)return;
  reason_=why;aborted_=true;active_=false;cancel_nav();phase(Phase::kAbort);
  finish_action(false,false,"abort",why);
 }
 bool observed()const{
  return steady()-obs_at_<=obs_timeout_ && observation_.detected &&
    observation_.geometry_valid && observation_.obstacle_free &&
    observation_.width_m>=width_+0.04 && observation_.clearance_m>=height_+0.01;
 }
 bool navigation_handoff_ready(){
  if(steady()-handoff_started_at_>8){
    abort("navigation_costmap_refresh_timeout");return false;
  }
  if(!clear_started_){
    if(!clear_global_->service_is_ready() || !clear_local_->service_is_ready())return false;
    clear_started_=true;
    const auto generation=clear_generation_;
    auto callback=[this,generation](rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedFuture f){
      if(generation!=clear_generation_)return;
      (void)f.get();
      if(++clear_count_==2)clear_done_stamp_=now().nanoseconds();
    };
    clear_global_->async_send_request(std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>(),callback);
    clear_local_->async_send_request(std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>(),callback);
  }
  if(clear_count_==2 && scan_stamp_>clear_done_stamp_ && required_scan_stamp_==0)
    required_scan_stamp_=scan_stamp_;
  return required_scan_stamp_>0 && grid_stamp_>=required_scan_stamp_;
 }
 void begin_fallback(const std::string & why){
  if(rerouting_)return;
  recovery_reason_=why;
  recovery_started_=steady();
  cancel_nav();
  nav_done_=false;nav_failed_=false;
  rerouting_=true;
  phase(Phase::kFallback);
  reason_=why;
 }
 bool usable_grid(const Grid & grid) const {
  const auto & o=grid.info.origin.orientation;
  return grid.header.frame_id=="map" && grid.info.resolution>0 &&
    o.x==0 && o.y==0 && o.z==0 && std::abs(o.w)==1 &&
    grid.data.size()==static_cast<size_t>(grid.info.width)*grid.info.height;
 }
 bool publish_keepout(){
  if(!map_ || !usable_grid(*map_))return false;
  Grid mask=*map_;
  mask.header.stamp=now();
  std::fill(mask.data.begin(),mask.data.end(),0);
  const auto & info=mask.info;
  bool any=false;
  for(unsigned j=0;j<info.height;++j){
    for(unsigned i=0;i<info.width;++i){
      const double x=info.origin.position.x+(i+0.5)*info.resolution;
      const double y=info.origin.position.y+(j+0.5)*info.resolution;
      if(std::abs(local_x(x,y)-center_x_)<=keepout_half_length_ &&
         std::abs(local_y(x,y)-center_y_)<=keepout_half_width_){
        mask.data[j*info.width+i]=100;
        any=true;
      }
    }
  }
  if(!any)return false;
  keepout_active_=true;
  mask_stamp_=rclcpp::Time(mask.header.stamp).nanoseconds();
  mask_pub_->publish(mask);
  return true;
 }
 bool keepout_applied() const {return keepout_verified_;}
 bool check_keepout() const {
  if(!keepout_active_ || !global_grid_ || grid_stamp_<mask_stamp_ ||
     !usable_grid(*global_grid_))return false;
  const auto & grid=*global_grid_;
  const auto & info=grid.info;
  bool any=false;
  for(unsigned j=0;j<info.height;++j){
    for(unsigned i=0;i<info.width;++i){
      const double x=info.origin.position.x+(i+0.5)*info.resolution;
      const double y=info.origin.position.y+(j+0.5)*info.resolution;
      if(std::abs(local_x(x,y)-center_x_)<0.75*keepout_half_length_ &&
         std::abs(local_y(x,y)-center_y_)<0.85*keepout_half_width_){
        if(grid.data[j*info.width+i]!=100)return false;
        any=true;
      }
    }
  }
  return any;
 }
 bool rear_clear(){
  if(!scan_ || !(scan_->angle_increment>0) || scan_->ranges.empty() ||
     scan_->range_max<=scan_->range_min)return false;
  const rclcpp::Time stamp(scan_->header.stamp,get_clock()->get_clock_type());
  const double age=(now()-stamp).seconds();
  if(age<0 || age>0.25)return false;
  try{
    const auto t=tf_.lookupTransform("base_link",scan_->header.frame_id,stamp);
    const auto & r=t.transform.rotation;
    const auto & p=t.transform.translation;
    const tf2::Transform scan_from_base=tf2::Transform(
      tf2::Quaternion(r.x,r.y,r.z,r.w),tf2::Vector3(p.x,p.y,p.z)).inverse();
    // Sample across the folded rear footprint and require valid coverage.
    for(int i=-8;i<=8;++i){
      const auto point=scan_from_base*tf2::Vector3(-0.52,-lateral_+i*(width_/16),p.z);
      const double angle=std::atan2(point.y(),point.x());
      const double distance=std::hypot(point.x(),point.y());
      bool clear=false;
      for(int turn=-1;turn<=1;++turn){
        const double index=(angle+turn*6.283185307179586-scan_->angle_min)/scan_->angle_increment;
        if(!std::isfinite(index) || index<0 || index>scan_->ranges.size()-1)continue;
        auto clear_ray=[&](double range){
          return distance<=scan_->range_max && range>=scan_->range_min && range>distance;
        };
        if(clear_ray(scan_->ranges[static_cast<size_t>(std::floor(index))]) &&
           clear_ray(scan_->ranges[static_cast<size_t>(std::ceil(index))]))clear=true;
      }
      if(!clear)return false;
    }
    return true;
  }catch(const tf2::TransformException&){return false;}
 }
 bool outside_tunnel() const {
  return x_<=entry_x_+0.04 || x_>=exit_x_-0.04 || std::abs(y_-center_y_)>outside_half_width_;
 }
 void recover(geometry_msgs::msg::Twist & velocity){
  if(steady()-recovery_started_>30){abort("recovery_timeout");return;}
  if(nav_pending_){reason_="recovery_waiting_for_navigation_cancel";return;}
  if(!state_.unfolded && !state_.folded && !outside_tunnel()){
    reason_="recovery_waiting_for_known_posture";
    return;
  }
  if(!outside_tunnel()){
    reason_="recovery_waiting_for_clear_rear";
    if(state_.folded && std::abs(wrap(heading()-yaw_))<0.08 &&
       std::abs(y_-folded_y())<0.07 && rear_clear()){
      reason_="recovery_retreat";
      velocity.linear.x=-direction_*0.08*std::cos(yaw_);
      velocity.linear.y=direction_*0.08*std::sin(yaw_);
    }
    return;
  }
  if(!state_.unfolded){
    reason_=state_.stopped?"recovery_unfold":"recovery_waiting_for_standstill";
    return;
  }
  if(!state_.stopped || !state_.gimbal_ready){
    reason_="recovery_waiting_for_normal_posture";
    return;
  }
  phase(Phase::kComplete);
  reason_="waiting_for_tunnel_keepout";
 }
 Request control_request(bool fresh,const geometry_msgs::msg::Twist & velocity){
  Request req;
  req.header.stamp=now();
  req.phase=static_cast<uint8_t>(phase_);
  req.explicit_selection=true;
  req.gimbal_mode=state_.unfolded?Command::GIMBAL_HOLD:Command::GIMBAL_STOW;
  if(fresh && !state_.fault && !(state_.folded && state_.unfolded) && !aborted_){
    const bool regular=phase_==Phase::kNormal || phase_==Phase::kApproach ||
      phase_==Phase::kComplete;
    if(regular && state_.unfolded && state_.gimbal_ready){
      req.chassis_mode=normal_mode_;
      req.gimbal_mode=Command::GIMBAL_AUTO;
      if((active_ && nav_handle_ && !finishing_) ||
         (!active_ && keepout_applied() && outside_tunnel() && steady()-localized_at_<0.5))
        req.source=Command::SOURCE_NAV2;
    }else if(active_){
      req.chassis_mode=Command::CHASSIS_NAV_DIRECT;
      req.gimbal_mode=Command::GIMBAL_STOW;
      if(phase_==Phase::kDetect || phase_==Phase::kAlign || phase_==Phase::kRestore)
        req.gimbal_mode=Command::GIMBAL_CENTER;
      if(phase_==Phase::kFold && state_.stopped &&
         (state_.centered || last_posture_==Command::POSTURE_FOLD))
        req.posture_request=Command::POSTURE_FOLD;
      if((phase_==Phase::kUnfold ||
          (phase_==Phase::kFallback && outside_tunnel() &&
           !state_.unfolded)) && state_.stopped)
        req.posture_request=Command::POSTURE_UNFOLD;
      const bool has_velocity=velocity.linear.x!=0 || velocity.linear.y!=0 || velocity.angular.z!=0;
      const bool ready=((phase_==Phase::kDetect || phase_==Phase::kAlign) && state_.centered) ||
        (phase_==Phase::kRestore && state_.unfolded && state_.centered && state_.gimbal_ready) ||
        ((phase_==Phase::kTraverse || phase_==Phase::kFallback) && state_.folded);
      if(ready && has_velocity)req.source=Command::SOURCE_TUNNEL;
    }
  }
  if(req.chassis_mode!=last_chassis_ || req.gimbal_mode!=last_gimbal_ ||
     req.posture_request!=last_posture_){
    ++request_id_;
    last_chassis_=req.chassis_mode;last_gimbal_=req.gimbal_mode;last_posture_=req.posture_request;
  }
  req.request_id=request_id_;
  if(state_.accepted_request_id!=request_id_ || state_.chassis_mode!=req.chassis_mode)
    req.source=Command::SOURCE_NONE;
  return req;
 }
 void tick(){
  if(steady()-lifecycle_check_at_>0.5 && !lifecycle_pending_ && lifecycle_->service_is_ready()){
    lifecycle_check_at_=steady();lifecycle_pending_=true;
    lifecycle_->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
      [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture f){
        nav_active_=f.get()->current_state.id==3;lifecycle_pending_=false;
      });
  }
  geometry_msgs::msg::TwistStamped velocity;
  velocity.header.stamp=now();velocity.header.frame_id="base_link";
  const bool localized=locate();
  const bool fresh=state_.valid && steady()-state_at_<0.5;
  if(localized)localized_at_=steady();
  if(active_){
    if(steady()-started_>180)abort("mission_timeout");
    else if(!fresh || state_.fault || (state_.folded && state_.unfolded))
      abort("controller_feedback_invalid");
    else if(!localized)abort("localization_transform_unavailable");
    else if(cancel_requested_ && !rerouting_)begin_fallback("cancel_requested");
    else if(nav_failed_ && post_)abort(rerouting_?"reroute_navigation_failed":"nav2_goal_failed");
    else if(nav_failed_)begin_fallback("approach_navigation_failed");
    else if(phase_==Phase::kTraverse && !state_.folded)abort("fold_state_lost_during_traverse");
    else if(post_){
      navigation(0,0,&final_goal_);
      if(nav_done_)finishing_=true;
      if(finishing_ && state_.stopped){
        active_=false;reason_="succeeded";phase(Phase::kNormal);
      }else reason_=finishing_?"stopping_at_goal":"post_tunnel_navigation";
    }else if(phase_==Phase::kComplete){
      if(!navigation_handoff_ready() || !keepout_applied()){
        if(!aborted_)reason_="refreshing_navigation_costmaps";
      }else if(!normal_ready() || nav_pending_){
        reason_="waiting_for_normal_controller_ack";
      }else if(has_final_){
        post_=true;nav_sent_=false;nav_done_=false;nav_failed_=false;
      }else{
        active_=false;
        reason_=rerouting_?recovery_reason_:"measured_exit_and_unfold";
        finish_action(!rerouting_,true,rerouting_?"recovered":"complete",reason_);
      }
    }else if(phase_==Phase::kFallback){
      recover(velocity.twist);
    }else{
      if(phase_==Phase::kApproach)navigation(staging_x(),center_y_);
      hnu_tunnel_core::TraverseInput in;
      in.at_staging_pose=nav_done_&&std::hypot(x_-staging_x(),y_-center_y_)<0.12;
      in.require_restore=true;
      in.restore_completed=state_.unfolded && state_.centered && state_.stopped &&
        std::abs(y_-center_y_)<0.012 && std::abs(wrap(heading()-yaw_))<0.025;
      in.observation_safe=observed();
      in.observation_available=steady()-obs_at_<=obs_timeout_ &&
        observation_.detected && observation_.geometry_valid;
      in.aligned=state_.centered && state_.stopped && state_.accepted_request_id==request_id_ &&
        std::abs(wrap(heading()-yaw_))<0.025 && std::abs(y_-folded_y())<0.012;
      const bool ack=state_.accepted_request_id==request_id_;
      in.fold_target=state_.folded;
      in.fold_completed=ack&&(phase_==Phase::kUnfold?state_.unfolded:state_.folded);
      in.fold_fault=state_.fault;
      // Center beyond roof edge plus the whole collision footprint and margin.
      in.exited_tunnel=beyond_exit() && std::abs(y_-folded_y())<0.08;
      auto out=fsm_->step(in,steady());
      const std::string detail=out.reason;
      if(out.phase==Phase::kFallback || detail=="unsafe_before_fold" ||
         detail=="unsafe_during_traverse" || detail=="observation_unavailable_timeout" ||
         detail=="traverse_timeout" || detail=="fold_timeout"){
        begin_fallback(detail);
      }else{
        phase(out.phase);reason_=detail;
        if(phase_==Phase::kAbort)abort(detail);
      }
      // At staging, turn toward the entrance if the scan cannot see the tunnel yet.
      if(phase_==Phase::kDetect && state_.unfolded && near_entry_side()){
        const double heading_error=wrap(heading()-yaw_);
        if(std::abs(heading_error)>0.025)
          velocity.twist.angular.z=bounded(0.8*heading_error,0.5);
      }else if(phase_==Phase::kAlign){
        const double lateral_error=folded_y()-y_;
        const double heading_error=wrap(heading()-yaw_);
        const double world_vy=std::abs(heading_error)<0.1 && std::abs(lateral_error)>0.012?bounded(0.8*lateral_error,0.06):0;
        velocity.twist.linear.x=std::sin(yaw_)*world_vy;
        velocity.twist.linear.y=std::cos(yaw_)*world_vy;
        velocity.twist.angular.z=std::abs(heading_error)>0.025?bounded(0.8*heading_error,0.3):0;
      }else if(phase_==Phase::kRestore){
        const double lateral_error=center_y_-y_;
        const double heading_error=wrap(heading()-yaw_);
        const double vy=std::abs(lateral_error)>0.012?bounded(.8*lateral_error,.06):0;
        velocity.twist.linear.x=std::sin(yaw_)*vy;
        velocity.twist.linear.y=std::cos(yaw_)*vy;
        velocity.twist.angular.z=std::abs(heading_error)>.025?bounded(.8*heading_error,.25):0;
      }else if(phase_==Phase::kTraverse && out.allow_traverse){
        if(!state_.folded)abort("fold_state_lost_during_traverse");
        else{
          const double world_vy=bounded(0.8*(folded_y()-y_),0.05);
          velocity.twist.linear.x=std::cos(yaw_)*direction_*0.10+std::sin(yaw_)*world_vy;
          velocity.twist.linear.y=-std::sin(yaw_)*direction_*0.10+std::cos(yaw_)*world_vy;
          velocity.twist.angular.z=bounded(0.8*wrap(heading()-yaw_),0.25);
        }

      }
    }
  }
  if(aborted_)velocity.twist=geometry_msgs::msg::Twist();
  std_msgs::msg::Bool ready;
  ready.data=!active_ && !aborted_ && localized && normal_ready() && keepout_applied() && !nav_pending_;
  ready_pub_->publish(ready);
  request_pub_->publish(control_request(fresh,velocity.twist));
  velocity_pub_->publish(velocity);
  std_msgs::msg::String status;
  std::ostringstream os;
  os<<"{\"active\":"<<(active_?"true":"false")<<",\"rerouting\":"<<(rerouting_?"true":"false")<<",\"phase\":\""
    <<hnu_tunnel_core::to_string(phase_)<<"\",\"reason\":\""<<reason_
    <<"\",\"localized\":"<<(localized?"true":"false")<<",\"x\":"<<x_
    <<",\"y\":"<<y_<<",\"yaw\":"<<yaw_<<",\"observation_safe\":"
    <<(observed()?"true":"false")<<",\"width\":"<<observation_.width_m
    <<",\"clearance\":"<<observation_.clearance_m
    <<",\"observation_reason\":\""<<observation_.reason.substr(0,observation_.reason.find(':'))
    <<"\",\"folded\":"<<(state_.folded?"true":"false")
    <<",\"unfolded\":"<<(state_.unfolded?"true":"false")
    <<",\"stopped\":"<<(state_.stopped?"true":"false")
    <<",\"controller_mode\":"<<static_cast<int>(state_.chassis_mode)
    <<",\"actual_wz\":"<<state_.velocity.angular.z<<"}";
  status.data=os.str();status_pub_->publish(status);
  if(handle_){auto f=std::make_shared<Traverse::Feedback>();
    f->phase=hnu_tunnel_core::to_string(phase_);f->detail=reason_;handle_->publish_feedback(f);}
 }
 tf2_ros::Buffer tf_;tf2_ros::TransformListener listener_;
 rclcpp_action::Client<Nav>::SharedPtr nav_;
 rclcpp_action::ClientGoalHandle<Nav>::SharedPtr nav_handle_;
 rclcpp_action::Server<Traverse>::SharedPtr action_;
 std::shared_ptr<rclcpp_action::ServerGoalHandle<Traverse>> handle_;
 rclcpp::Publisher<Request>::SharedPtr request_pub_;
 rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
 rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
 rclcpp::Subscription<State>::SharedPtr state_sub_;
 rclcpp::Subscription<Observation>::SharedPtr obs_sub_;
 rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
 rclcpp::TimerBase::SharedPtr timer_;
 std::unique_ptr<hnu_tunnel_core::TraverseStateMachine> fsm_;
 bool cancel_requested_{false};
 rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr lifecycle_;
 bool nav_active_{false},lifecycle_pending_{false};
 double lifecycle_check_at_{-1e9};
 rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_,clear_local_;
 rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
 rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
 bool clear_started_{false};int clear_count_{0};uint64_t clear_generation_{0};
 int64_t scan_stamp_{0},grid_stamp_{0},clear_done_stamp_{0},required_scan_stamp_{0};
 double handoff_started_at_{0};
 State state_;Observation observation_;geometry_msgs::msg::PoseStamped final_goal_;
 Phase phase_{Phase::kNormal};uint64_t request_id_{1},nav_epoch_{0};
 bool active_{false},aborted_{false},post_{false},finishing_{false},has_final_{false};
 int direction_{1};
 double keepout_half_length_,keepout_half_width_,outside_half_width_;
 double axis_yaw_{0},localized_at_{-1e9},recovery_started_{0};
 std::string recovery_reason_;
 bool nav_pending_{false};
 bool nav_sent_{false},nav_done_{false},nav_failed_{false};
 double state_at_{-1e9},obs_at_{-1e9},started_{0},x_{0},y_{0},yaw_{0};
 Grid::ConstSharedPtr map_,global_grid_;
 sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
 rclcpp::Subscription<Grid>::SharedPtr map_sub_;
 rclcpp::Publisher<Grid>::SharedPtr mask_pub_;
 rclcpp::Publisher<FilterInfo>::SharedPtr filter_pub_;
 bool keepout_active_{false},keepout_verified_{false},rerouting_{false};
 int64_t mask_stamp_{0},state_stamp_{-1};
 uint8_t normal_mode_{Command::CHASSIS_SPIN};
 uint8_t last_chassis_{Command::CHASSIS_STOP},last_gimbal_{Command::GIMBAL_HOLD};
 uint8_t last_posture_{Command::POSTURE_KEEP};
 int64_t obs_stamp_{-1};std::string tunnel_id_,reason_{"idle"};
 double center_x_,center_y_,lateral_,entry_x_,exit_x_,width_,height_,obs_timeout_;
};
}
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Mission>());
rclcpp::shutdown();return 0;}
