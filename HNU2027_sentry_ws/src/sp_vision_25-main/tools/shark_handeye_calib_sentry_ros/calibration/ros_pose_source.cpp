#include "ros_pose_source.hpp"
#include "pose_record.hpp"
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <sstream>

namespace calibration {
namespace {
std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    Clock::now().time_since_epoch()).count();
}
}
RosPoseSource::RosPoseSource(const RosSourceConfig & config, PoseBuffer & buffer)
: config_(config), buffer_(buffer),
  mapper_(config.maximum_pose_age_ms,config.maximum_stream_gap_ms,
          config.maximum_clock_jump_ms,config.future_tolerance_ms)
{
  if (config.topic.empty() || config.topic.front()!='/')
    throw std::runtime_error("ROS topic must be an explicit absolute name");
  if (config.first_pose_timeout_ms<=0) throw std::runtime_error("invalid first pose timeout");
  context_=std::make_shared<rclcpp::Context>();
  context_->init(0,nullptr);
  auto options=rclcpp::NodeOptions().context(context_);
  options.parameter_overrides({rclcpp::Parameter("use_sim_time",false)});
  node_=std::make_shared<rclcpp::Node>(config.node_name,options);
  // A best-effort subscriber can consume the bridge's reliable publisher too.
  auto qos=rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
  subscription_=node_->create_subscription<pb_rm_interfaces::msg::AutoAimData>(
    config.topic,qos,std::bind(&RosPoseSource::callback,this,
                              std::placeholders::_1,std::placeholders::_2));
  timer_=node_->create_wall_timer(std::chrono::milliseconds(50),
    std::bind(&RosPoseSource::watchdog,this));
  rclcpp::ExecutorOptions executor_options;
  executor_options.context=context_;
  executor_=std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  executor_->add_node(node_);
  thread_=std::thread([this] {
    try { executor_->spin(); }
    catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(mutex_);
      fault_locked(std::string("ROS executor failed: ")+e.what());
    }
  });
}
RosPoseSource::~RosPoseSource()
{
  if (executor_) executor_->cancel();
  if (thread_.joinable()) thread_.join();
  if (context_ && context_->is_valid()) context_->shutdown("handeye receiver stopped");
}
void RosPoseSource::fault_locked(const std::string & reason)
{
  mapper_.invalidate(reason);
  stats_.reference_lost=true;
  stats_.fault=reason;
  buffer_.clear_on_reset();
  cv_.notify_all();
}
void RosPoseSource::callback(const pb_rm_interfaces::msg::AutoAimData::SharedPtr msg,
                             const rclcpp::MessageInfo & info)
{
  const auto callback_steady_ns=steady_ns();
  const auto callback_ros_ns=node_->now().nanoseconds();
  std::lock_guard<std::mutex> lock(mutex_);
  ++stats_.received;
  if (stats_.reference_lost) return;
  const auto & gid=info.get_rmw_message_info().publisher_gid;
  if (have_publisher_gid_ && !std::equal(publisher_gid_.begin(),publisher_gid_.end(),gid.data)) {
    fault_locked("ROS publisher identity changed; start a new dataset");
    return;
  }
  if ((!config_.expected_frame_id.empty() && msg->header.frame_id!=config_.expected_frame_id) ||
      msg->header.stamp.nanosec>=1000000000U) { ++stats_.invalid; return; }
  ImuPose raw;
  raw.q_wxyz=msg->q;
  raw.yaw_rad=msg->yaw;
  raw.pitch_rad=msg->pitch;
  raw.yaw_velocity_rad_s=msg->yaw_vel;
  raw.pitch_velocity_rad_s=msg->pitch_vel;
  raw.bullet_speed_m_s=msg->bullet_speed;
  Eigen::Quaterniond q;
  try {
    // Convert once at the ROS receive boundary (MCU FRD -> SP FLU).
    q=pose_quaternion(mcu_pose_to_sp(raw));
    if (!std::isfinite(raw.yaw_rad) || !std::isfinite(raw.pitch_rad) ||
        !std::isfinite(raw.yaw_velocity_rad_s) || !std::isfinite(raw.pitch_velocity_rad_s) ||
        !std::isfinite(raw.bullet_speed_m_s)) throw std::runtime_error("nonfinite feedback");
  } catch (...) { ++stats_.invalid; return; }
  const auto header_ns=std::int64_t(msg->header.stamp.sec)*1000000000LL+msg->header.stamp.nanosec;
  const auto mapped=mapper_.observe(header_ns,callback_ros_ns,callback_steady_ns);
  using State=RosTimeMapper::State;
  switch(mapped.state) {
    case State::invalid: ++stats_.invalid; return;
    case State::stale: ++stats_.stale; return;
    case State::future: ++stats_.future; return;
    case State::duplicate: ++stats_.duplicate; return;
    case State::reference_lost: fault_locked(mapper_.reason()); return;
    case State::accepted: break;
  }
  PoseSample sample;
  sample.raw=raw;
  sample.q=q;
  sample.received_at=Clock::time_point(std::chrono::nanoseconds(mapped.pose_steady_ns));
  sample.receive_index=++stats_.accepted;
  sample.ros_header_stamp_ns=header_ns;
  sample.callback_ros_stamp_ns=callback_ros_ns;
  sample.callback_steady_ns=callback_steady_ns;
  sample.message_age_ms=mapped.age_ms;
  sample.topic=config_.topic;
  sample.frame_id=msg->header.frame_id;
  std::copy(gid.data,gid.data+RMW_GID_STORAGE_SIZE,publisher_gid_.begin());
  have_publisher_gid_=true;
  std::ostringstream gid_text;
  for (auto byte:publisher_gid_) gid_text<<std::hex<<std::setw(2)<<std::setfill('0')<<int(byte);
  sample.publisher_gid=gid_text.str();
  buffer_.push(sample,true);
  cv_.notify_all();
}
void RosPoseSource::watchdog()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (stats_.reference_lost) return;
  bool simulation=false;
  node_->get_parameter("use_sim_time",simulation);
  if (simulation) { fault_locked("use_sim_time must remain false"); return; }
  stats_.publishers=node_->count_publishers(config_.topic);
  if (stats_.publishers>1) { fault_locked("multiple publishers on pose topic; choose one source"); return; }
  if (mapper_.check_silence(steady_ns())) fault_locked(mapper_.reason());
}
bool RosPoseSource::wait_for_first_pose()
{
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock,std::chrono::milliseconds(config_.first_pose_timeout_ms),
    [this] { return stats_.accepted>0 || stats_.reference_lost; });
  return stats_.accepted>0 && !stats_.reference_lost;
}
RosSourceStats RosPoseSource::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}
}  // namespace calibration
