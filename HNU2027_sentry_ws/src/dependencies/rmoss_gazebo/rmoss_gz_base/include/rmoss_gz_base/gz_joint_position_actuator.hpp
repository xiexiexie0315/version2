#pragma once

#include <ignition/msgs/double.pb.h>
#include <ignition/transport/Node.hh>

#include "rmoss_gz_base/hardware_interface.hpp"

namespace rmoss_gz_base
{
class JointPositionActuator : public Actuator<double>
{
public:
  JointPositionActuator(ignition::transport::Node & transport, const std::string & topic)
  : publisher_(transport.Advertise<ignition::msgs::Double>(topic)) {}

  void set(const double & position) override
  {
    ignition::msgs::Double message;
    message.set_data(position);
    publisher_.Publish(message);
  }

private:
  ignition::transport::Node::Publisher publisher_;
};
}  // namespace rmoss_gz_base
