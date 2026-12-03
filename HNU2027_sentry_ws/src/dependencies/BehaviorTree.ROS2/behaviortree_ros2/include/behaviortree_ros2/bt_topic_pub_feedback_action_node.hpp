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

#pragma once

#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"

namespace BT
{

// Publish one command, then wait for task-specific feedback on the existing ROS executor.
template <class CommandT, class FeedbackT>
class RosTopicPubFeedbackActionNode : public StatefulActionNode
{
public:
  using Clock = std::chrono::steady_clock;
  struct FeedbackSample
  {
    typename FeedbackT::SharedPtr message;
    Clock::time_point received;
  };

  RosTopicPubFeedbackActionNode(const std::string& name, const NodeConfig& config,
                                const RosNodeParams& params)
    : StatefulActionNode(name, config), node_(params.nh.lock())
  {
    if(!node_)
    {
      throw std::invalid_argument("ROS node expired");
    }
  }

  static PortsList providedBasicPorts(PortsList addition, double timeout = 10.0)
  {
    PortsList ports = { InputPort<double>("timeout", timeout,
                                          "Command and feedback timeout") };
    ports.insert(addition.begin(), addition.end());
    return ports;
  }

  NodeStatus onStart() final
  {
    getInput("timeout", timeout_);
    if(!publisher_ || !std::isfinite(timeout_) || timeout_ <= 0 || !onRequestStart())
    {
      return NodeStatus::FAILURE;
    }
    restartRequest();
    onWaiting();
    return NodeStatus::RUNNING;
  }

  NodeStatus onRunning() final
  {
    onWaiting();
    if(std::chrono::duration<double>(Clock::now() - started_).count() > timeout_)
    {
      return onTimeout();
    }
    if(!sent_)
    {
      if(publisher_->get_subscription_count() < minimum_subscribers_)
      {
        return NodeStatus::RUNNING;
      }
      const auto ready = readyToPublish();
      if(ready != NodeStatus::SUCCESS)
      {
        return ready;
      }
      CommandT message;
      if(!setMessage(message))
      {
        return NodeStatus::FAILURE;
      }
      sent_at_ = Clock::now();
      publisher_->publish(message);
      sent_ = true;
      return NodeStatus::RUNNING;
    }
    return onFeedback();
  }

  void onHalted() final
  {
    onInterrupted();
  }

protected:
  void configureTopics(const std::string& command_topic,
                       const std::vector<std::string>& feedback_topics,
                       std::size_t minimum_subscribers = 1)
  {
    if(command_topic.empty() || feedback_topics.empty())
    {
      throw std::invalid_argument("Command and feedback topics must not be empty");
    }
    minimum_subscribers_ = minimum_subscribers;
    publisher_ = node_->template create_publisher<CommandT>(command_topic, 10);
    for(const auto& topic : feedback_topics)
    {
      if(topic.empty())
      {
        throw std::invalid_argument("Feedback topic must not be empty");
      }
      const auto cache = std::make_shared<FeedbackCache>();
      feedback_.push_back(cache);
      subscriptions_.push_back(node_->template create_subscription<FeedbackT>(
          topic, rclcpp::QoS(10).reliable().transient_local(),
          [cache](typename FeedbackT::SharedPtr message) {
            std::lock_guard<std::mutex> lock(cache->mutex);
            cache->samples.push_back({ std::move(message), Clock::now() });
            if(cache->samples.size() > 32)
            {
              cache->samples.pop_front();
            }
          }));
    }
  }

  FeedbackSample
  latestFeedback(std::size_t channel,
                 const std::function<bool(const FeedbackT&)>& matches = {}) const
  {
    const auto& cache = feedback_.at(channel);
    std::lock_guard<std::mutex> lock(cache->mutex);
    for(auto it = cache->samples.rbegin(); it != cache->samples.rend(); ++it)
    {
      if(!matches || matches(*it->message))
      {
        return *it;
      }
    }
    return {};
  }

  bool feedbackFresh(const FeedbackSample& sample, double age) const
  {
    return sample.message &&
           std::chrono::duration<double>(Clock::now() - sample.received).count() <= age;
  }

  void restartRequest()
  {
    started_ = Clock::now();
    sent_ = false;
  }

  void setMinimumSubscribers(std::size_t count)
  {
    minimum_subscribers_ = count;
  }
  bool requestSent() const
  {
    return sent_;
  }
  Clock::time_point sentAt() const
  {
    return sent_at_;
  }
  void publishMessage(const CommandT& message)
  {
    publisher_->publish(message);
  }

  virtual bool onRequestStart()
  {
    return true;
  }
  virtual NodeStatus readyToPublish()
  {
    return NodeStatus::SUCCESS;
  }
  virtual bool setMessage(CommandT& message) = 0;
  virtual NodeStatus onFeedback() = 0;
  virtual void onWaiting()
  {}
  virtual void onInterrupted()
  {}
  virtual NodeStatus onTimeout()
  {
    RCLCPP_ERROR(node_->get_logger(), "%s: command or feedback timed out",
                 name().c_str());
    onInterrupted();
    return NodeStatus::FAILURE;
  }

  std::shared_ptr<rclcpp::Node> node_;

private:
  struct FeedbackCache
  {
    std::mutex mutex;
    std::deque<FeedbackSample> samples;
  };

  typename rclcpp::Publisher<CommandT>::SharedPtr publisher_;
  std::vector<typename rclcpp::Subscription<FeedbackT>::SharedPtr> subscriptions_;
  std::vector<std::shared_ptr<FeedbackCache>> feedback_;
  Clock::time_point started_, sent_at_;
  double timeout_{ 10.0 };
  std::size_t minimum_subscribers_{ 1 };
  bool sent_{ false };
};

}  // namespace BT
