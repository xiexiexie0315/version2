#include <chrono>
#include <mutex>
#include <string>

#include <ignition/gazebo/System.hh>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace rmoss_gz_plugins
{
class DriveWatchdog : public ignition::gazebo::System,
  public ignition::gazebo::ISystemConfigure,
  public ignition::gazebo::ISystemPreUpdate
{
public:
  void Configure(const ignition::gazebo::Entity &,
    const std::shared_ptr<const sdf::Element> & sdf,
    ignition::gazebo::EntityComponentManager &,
    ignition::gazebo::EventManager &) override
  {
    const auto topic = sdf->Get<std::string>("topic");
    output_ = transport_.Advertise<ignition::msgs::Twist>(topic + "/velocity_control");
    transport_.Subscribe(topic, &DriveWatchdog::OnCommand, this);
  }

  void PreUpdate(const ignition::gazebo::UpdateInfo & info,
    ignition::gazebo::EntityComponentManager &) override
  {
    if (info.paused) {
      return;
    }
    ignition::msgs::Twist command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::chrono::steady_clock::now() - received_ <= std::chrono::milliseconds(400)) {
        command = command_;
      }
    }
    output_.Publish(command);
  }

private:
  void OnCommand(const ignition::msgs::Twist & command)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    command_ = command;
    received_ = std::chrono::steady_clock::now();
  }

  std::mutex mutex_;
  ignition::msgs::Twist command_;
  std::chrono::steady_clock::time_point received_{};
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher output_;
};
}  // namespace rmoss_gz_plugins

IGNITION_ADD_PLUGIN(rmoss_gz_plugins::DriveWatchdog, ignition::gazebo::System,
  ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPreUpdate)
