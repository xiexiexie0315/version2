// Copyright 2026 HNU Robotics Team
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

#ifndef PB_NAV2_PLUGINS__LAYERS__TUNNEL_GATE_LAYER_HPP_
#define PB_NAV2_PLUGINS__LAYERS__TUNNEL_GATE_LAYER_HPP_

#include <array>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "pb_rm_interfaces/msg/tunnel_gate_state.hpp"
#include "pb_rm_interfaces/srv/set_tunnel_gate.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace pb_nav2_costmap_2d
{
class TunnelGateLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override { return false; }
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;

private:
  using Point = std::array<double, 2>;
  using State = pb_rm_interfaces::msg::TunnelGateState;
  using Service = pb_rm_interfaces::srv::SetTunnelGate;
  struct Gate
  {
    std::string id;
    std::vector<Point> polygon;
    bool requested_open{false};
    bool applied_open{false};
    bool has_applied{false};
    uint64_t requested_revision{0};
    uint64_t applied_revision{0};
  };
  struct CycleGate
  {
    std::size_t index;
    std::vector<Point> polygon;
    bool open;
    uint64_t revision;
  };
  void loadConfig(const std::string &);
  void setGate(const std::shared_ptr<Service::Request>, std::shared_ptr<Service::Response>);
  void publishStates();
  static bool intersectsCell(const std::vector<Point> &, double, double, double);
  std::mutex state_mutex_;
  std::vector<Gate> gates_;
  std::vector<CycleGate> cycle_gates_;
  std::string config_frame_;
  std::string transform_reason_{"waiting_for_map_update"};
  bool active_{false};
  bool transform_valid_{false};
  bool cycle_valid_{false};
  uint64_t revision_{0};
  uint64_t completed_cycle_{0};
  uint64_t published_cycle_{0};
  double previous_min_x_{0}, previous_min_y_{0}, previous_max_x_{0}, previous_max_y_{0};
  bool previous_bounds_{false};
  double max_transform_age_{0.5};
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp_lifecycle::LifecyclePublisher<State>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};
}  // namespace pb_nav2_costmap_2d
#endif  // PB_NAV2_PLUGINS__LAYERS__TUNNEL_GATE_LAYER_HPP_
