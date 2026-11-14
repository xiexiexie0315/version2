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
#include "sensor_msgs/msg/laser_scan.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "hnu_sentry_interfaces/action/traverse_tunnel.hpp"
#include "hnu_sentry_interfaces/msg/tunnel_observation.hpp"
#include "hnu_tunnel_core/traverse_state_machine.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
namespace {
using Phase=hnu_tunnel_core::TraversePhase;
using Nav=nav2_msgs::action::NavigateToPose;
using Traverse=hnu_sentry_interfaces::action::TraverseTunnel;
using Observation=hnu_sentry_interfaces::msg::TunnelObservation;
using Grid=nav_msgs::msg::OccupancyGrid;
using FilterInfo=nav2_msgs::msg::CostmapFilterInfo;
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
  fold_wait_=declare_parameter("fold_wait_s", 5.0);
  unfold_wait_=declare_parameter("unfold_wait_s", 5.0);
  if(!std::isfinite(fold_wait_) || fold_wait_<=0 ||
     !std::isfinite(unfold_wait_) || unfold_wait_<=0)
    throw std::invalid_argument("posture waits must be finite and positive");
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

  posture_pub_=create_publisher<std_msgs::msg::UInt8>("/tunnel/posture",1);
  const auto nav_topic=declare_parameter<std::string>("nav2_velocity_topic","/navigation/cmd_vel");
  const auto output_topic=declare_parameter<std::string>("output_velocity_topic","/cmd_vel");
  if(get_node_topics_interface()->resolve_topic_name(nav_topic)==
     get_node_topics_interface()->resolve_topic_name(output_topic))
    throw std::invalid_argument("Nav2 input and velocity output must be different topics");
  velocity_pub_=create_publisher<geometry_msgs::msg::Twist>(output_topic,1);
  nav_velocity_sub_=create_subscription<geometry_msgs::msg::Twist>(
    nav_topic,1,[this](geometry_msgs::msg::Twist::ConstSharedPtr msg){
      if(!owns_velocity() && std::isfinite(msg->linear.x) &&
         std::isfinite(msg->linear.y) && std::isfinite(msg->angular.z)){
        nav_velocity_=*msg;
        nav_velocity_at_=steady();
      }
    });
  stop_sub_=create_subscription<std_msgs::msg::Bool>(
    "/robot/emergency_stop",1,[this](std_msgs::msg::Bool::ConstSharedPtr msg){
      emergency_stop_=msg->data;
      if(emergency_stop_)nav_velocity_at_=-1e9;
    });
  ready_pub_=create_publisher<std_msgs::msg::Bool>("/tunnel/navigation_ready",1);
  status_pub_=create_publisher<std_msgs::msg::String>("/mission/status",10);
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
 void phase(Phase next){
   phase_=next;
   phase_started_=steady();
   if(next==Phase::kComplete)handoff_started_at_=phase_started_;
 }
 bool owns_velocity() const {
   return aborted_ || (active_ && !post_ && phase_!=Phase::kApproach);
 }
 double staging_x() const {return direction_==1?entry_x_:exit_x_;}
 double destination_x() const {return direction_==1?exit_x_:entry_x_;}
 double heading() const {return direction_==1?0.0:std::acos(-1.0);}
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
   return !emergency_stop_ && !fold_requested_ && outside_tunnel();
 }
 void start(){
  if(emergency_stop_ || aborted_ || !locate() || !normal_ready() || !keepout_applied()){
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
  ++clear_generation_;clear_started_=false;clear_count_=0;clear_done_stamp_=0;required_scan_stamp_=0;
  cancel_requested_=false;active_=true;aborted_=false;post_=false;nav_sent_=false;
  observation_lost_at_=0;
  nav_done_=false;nav_failed_=false;started_=steady();
  phase(Phase::kApproach);reason_="approach";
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
    if(!g){nav_pending_=false;nav_cancel_pending_=false;}
    if(epoch!=nav_epoch_){if(g)nav_->async_cancel_goal(g);return;}
    nav_handle_=g;if(!g)nav_failed_=true;
  };
  opts.result_callback=[this,epoch](const rclcpp_action::ClientGoalHandle<Nav>::WrappedResult& r){
    nav_pending_=false;
    nav_cancel_pending_=false;
    nav_velocity_at_=-1e9;
    nav_handle_.reset();
    if(epoch!=nav_epoch_)return;
    nav_done_=r.code==rclcpp_action::ResultCode::SUCCEEDED;
    nav_failed_=!nav_done_;
  };
  nav_->async_send_goal(goal,opts);
 }
 void cancel_nav(){
  ++nav_epoch_;
  nav_cancel_pending_=nav_pending_;
  nav_velocity_at_=-1e9;
  if(nav_handle_){try{nav_->async_cancel_goal(nav_handle_);}catch(const rclcpp_action::exceptions::UnknownGoalHandleError&){}}
  nav_handle_.reset();nav_sent_=false;
 }
 void abort(const std::string& why){
  if(aborted_)return;
  const bool safe_to_resume=phase_==Phase::kApproach && !emergency_stop_ &&
    why!="localization_transform_unavailable" && outside_tunnel();
  reason_=why;aborted_=!safe_to_resume;active_=false;cancel_nav();phase(Phase::kAbort);
  finish_action(false,safe_to_resume,"abort",why);
 }
 bool observed()const{
  return steady()-obs_at_<=obs_timeout_ && observation_.header.frame_id=="map" &&
    observation_.tunnel_id==tunnel_id_ && observation_.detected &&
    observation_.geometry_valid && observation_.obstacle_free &&
    std::isfinite(observation_.center.position.x) &&
    std::isfinite(observation_.center.position.y) && std::isfinite(observation_.axis_yaw) &&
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
 bool outside_tunnel() const {
  return x_<=entry_x_+0.04 || x_>=exit_x_-0.04 || std::abs(y_-center_y_)>outside_half_width_;
 }
 double heading_error() const {
   const double axis=observation_.axis_yaw-axis_yaw_;
   return wrap(heading()+std::remainder(axis,std::acos(-1.0))-yaw_);
 }
 double lateral_error() const {
   const auto & center=observation_.center.position;
   return local_y(center.x,center.y)+direction_*lateral_-y_;
 }
 void drive_in_tunnel(geometry_msgs::msg::Twist & velocity, bool forward) const {
   const double error=heading_error();
   const double offset=lateral_error();
   const double vy=forward?bounded(0.8*offset,0.05):
     (std::abs(error)<0.1 && std::abs(offset)>0.012?bounded(0.8*offset,0.06):0.0);
   const double vx=forward?direction_*0.10:0.0;
   velocity.linear.x=std::cos(yaw_)*vx+std::sin(yaw_)*vy;
   velocity.linear.y=-std::sin(yaw_)*vx+std::cos(yaw_)*vy;
   velocity.angular.z=std::abs(error)>0.025?bounded(0.8*error,0.3):0.0;
 }
 void step(geometry_msgs::msg::Twist & velocity,double time){
   const double elapsed=time-phase_started_;
   switch(phase_){
     case Phase::kApproach:
       if(nav_failed_ || elapsed>60){abort("approach_navigation_failed");return;}
       if(nav_done_ && std::hypot(x_-staging_x(),y_-center_y_)>0.12){
         abort("staging_pose_mismatch");return;
       }
       if(nav_done_){
         nav_velocity_at_=-1e9;
         fold_requested_=true;
         phase(Phase::kFold);
         reason_="fold_wait";
       }else{
         navigation(staging_x(),center_y_);
       }
       return;
     case Phase::kFold:
       if(elapsed>=fold_wait_){phase(Phase::kAlign);reason_="align";}
       return;
     case Phase::kAlign:
       if(elapsed>20){abort("alignment_timeout");return;}
       if(!observed()){
         // At the staging point, face the configured entrance to acquire a scan.
         const double error=wrap(heading()-yaw_);
         if(near_entry_side() && std::abs(error)>0.025)
           velocity.angular.z=bounded(0.8*error,0.3);
         return;
       }
       if(std::abs(heading_error())<=0.025 && std::abs(lateral_error())<=0.012){phase(Phase::kTraverse);reason_="traverse";}
       else drive_in_tunnel(velocity,false);
       return;
     case Phase::kTraverse:
       if(beyond_exit() && std::abs(y_-center_y_-direction_*lateral_)<0.08){
         fold_requested_=false;
         phase(Phase::kUnfold);
         reason_="unfold_wait";
       }else if(elapsed>30){
         abort("traverse_timeout");
       }else if(observed()){
         observation_lost_at_=0;
         drive_in_tunnel(velocity,true);
       }else{
         if(observation_lost_at_==0)observation_lost_at_=time;
         if(time-observation_lost_at_>obs_timeout_)abort("observation_lost");
       }
       return;
     case Phase::kUnfold:
       if(elapsed>=unfold_wait_){phase(Phase::kComplete);reason_="refreshing_navigation_costmaps";}
       return;
     case Phase::kComplete:
       if(!navigation_handoff_ready() || !keepout_applied())return;
       nav_velocity_at_=-1e9;
       if(has_final_){
         post_=true;nav_sent_=false;nav_done_=false;nav_failed_=false;
       }else{
         active_=false;
         reason_="complete";
         finish_action(true,true,"complete",reason_);
       }
       return;
     default:
       abort("invalid_tunnel_phase");
   }
 }
 void tick(){
  if(steady()-lifecycle_check_at_>0.5 && !lifecycle_pending_ && lifecycle_->service_is_ready()){
    lifecycle_check_at_=steady();lifecycle_pending_=true;
    lifecycle_->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
      [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture f){
        nav_active_=f.get()->current_state.id==3;lifecycle_pending_=false;
      });
  }
  geometry_msgs::msg::Twist velocity;
  const double time=steady();
  const bool localized=locate();
  const bool owned_before=owns_velocity();
  if(active_){
    if(emergency_stop_)abort("emergency_stop");
    else if(!localized)abort("localization_transform_unavailable");
    else if(cancel_requested_)abort("cancel_requested");
    else if(time-started_>180)abort("mission_timeout");
    else if(post_){
      if(nav_failed_)abort("nav2_goal_failed");
      else if(nav_done_){
        active_=false;nav_velocity_at_=-1e9;phase(Phase::kNormal);reason_="succeeded";
      }else{
        navigation(0,0,&final_goal_);
        reason_="post_tunnel_navigation";
      }
    }else step(velocity,time);
  }
  const bool nav_allowed=localized && keepout_applied() && !nav_cancel_pending_ && !owns_velocity() &&
    !emergency_stop_ && !owned_before;
  if(nav_allowed && time-nav_velocity_at_<=0.25)velocity=nav_velocity_;
  if(aborted_ || emergency_stop_)velocity=geometry_msgs::msg::Twist();
  velocity_pub_->publish(velocity);
  std_msgs::msg::UInt8 posture;
  posture.data=fold_requested_?1:0;
  if(posture_started_ || fold_requested_){
    posture_started_=true;
    posture_pub_->publish(posture);
  }
  std_msgs::msg::Bool ready;
  ready.data=!active_ && !aborted_ && localized && normal_ready() &&
    keepout_applied() && !nav_pending_;
  ready_pub_->publish(ready);
  std_msgs::msg::String status;
  std::ostringstream os;
  os<<"{\"active\":"<<(active_?"true":"false")<<",\"navigation_ready\":"<<(ready.data?"true":"false")<<",\"phase\":\""
    <<hnu_tunnel_core::to_string(phase_)<<"\",\"reason\":\""<<reason_
    <<"\",\"localized\":"<<(localized?"true":"false")<<",\"x\":"<<x_
    <<",\"y\":"<<y_<<",\"yaw\":"<<yaw_<<",\"observation_safe\":"
    <<(observed()?"true":"false")<<",\"width\":"<<observation_.width_m
    <<",\"clearance\":"<<observation_.clearance_m
    <<",\"observation_reason\":\""<<observation_.reason.substr(0,observation_.reason.find(':'))
    <<"\",\"posture\":"<<static_cast<int>(posture.data)<<"}";
  status.data=os.str();status_pub_->publish(status);
  if(handle_){auto f=std::make_shared<Traverse::Feedback>();
    f->phase=hnu_tunnel_core::to_string(phase_);f->detail=reason_;handle_->publish_feedback(f);}
 }
 tf2_ros::Buffer tf_;tf2_ros::TransformListener listener_;
 rclcpp_action::Client<Nav>::SharedPtr nav_;
 rclcpp_action::ClientGoalHandle<Nav>::SharedPtr nav_handle_;
 rclcpp_action::Server<Traverse>::SharedPtr action_;
 std::shared_ptr<rclcpp_action::ServerGoalHandle<Traverse>> handle_;
 rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr posture_pub_;
 rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
 rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_velocity_sub_;
 rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
 rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
 rclcpp::Subscription<Observation>::SharedPtr obs_sub_;
 rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
 rclcpp::TimerBase::SharedPtr timer_;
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
 Observation observation_;geometry_msgs::msg::PoseStamped final_goal_;
 Phase phase_{Phase::kNormal};uint64_t nav_epoch_{0};
 bool active_{false},aborted_{false},post_{false},has_final_{false};
 int direction_{1};
 double keepout_half_length_,keepout_half_width_,outside_half_width_;
 double axis_yaw_{0};
 bool nav_pending_{false},nav_cancel_pending_{false};
 bool nav_sent_{false},nav_done_{false},nav_failed_{false};
 double obs_at_{-1e9},started_{0},x_{0},y_{0},yaw_{0};
 Grid::ConstSharedPtr map_,global_grid_;
 sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
 rclcpp::Subscription<Grid>::SharedPtr map_sub_;
 rclcpp::Publisher<Grid>::SharedPtr mask_pub_;
 rclcpp::Publisher<FilterInfo>::SharedPtr filter_pub_;
 bool keepout_active_{false},keepout_verified_{false};
 int64_t mask_stamp_{0};
 int64_t obs_stamp_{-1};std::string tunnel_id_,reason_{"idle"};
 bool fold_requested_{false},posture_started_{false},emergency_stop_{false};
 geometry_msgs::msg::Twist nav_velocity_;
 double nav_velocity_at_{-1e9},phase_started_{0},observation_lost_at_{0};
 double fold_wait_,unfold_wait_;
 double center_x_,center_y_,lateral_,entry_x_,exit_x_,width_,height_,obs_timeout_;
};
}
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Mission>());
rclcpp::shutdown();return 0;}
