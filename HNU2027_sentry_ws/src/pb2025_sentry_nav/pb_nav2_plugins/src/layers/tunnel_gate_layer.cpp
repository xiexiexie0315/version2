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

#include "pb_nav2_plugins/layers/tunnel_gate_layer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_nav2_costmap_2d
{
namespace
{
constexpr double kEpsilon = 1e-9;
using Point = std::array<double, 2>;

double cross(const Point & a, const Point & b, const Point & p)
{
  return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}

void validatePolygon(const std::vector<Point> & polygon)
{
  if (polygon.size() < 3) {
    throw std::invalid_argument("gate_polygon needs at least 3 vertices");
  }
  for (const auto & p : polygon) {
    if (!std::isfinite(p[0]) || !std::isfinite(p[1])) {
      throw std::invalid_argument("Non-finite gate vertex");
    }
  }
  int winding = 0;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    if (std::hypot(a[0] - b[0], a[1] - b[1]) < kEpsilon) {
      throw std::invalid_argument("Duplicate gate vertex");
    }
    for (std::size_t j = 0; j < polygon.size(); ++j) {
      if (j == i || j == (i + 1) % polygon.size()) {
        continue;
      }
      const double side = cross(a, b, polygon[j]);
      if (std::abs(side) < kEpsilon) {
        throw std::invalid_argument("Degenerate gate polygon");
      }
      const int sign = side > 0 ? 1 : -1;
      if (winding != 0 && sign != winding) {
        throw std::invalid_argument("gate_polygon must be convex and not self-intersecting");
      }
      winding = sign;
    }
  }
}
}  // namespace

void TunnelGateLayer::loadParameters()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Costmap node expired");
  }
  declareParameter("frame_id", rclcpp::ParameterValue(std::string("map")));
  declareParameter("default_open", rclcpp::ParameterValue(false));
  declareParameter("tunnel_ids", rclcpp::ParameterValue(std::vector<std::string>{}));
  node->get_parameter(name_ + ".frame_id", config_frame_);
  if (
    config_frame_.empty() || config_frame_.front() == '/' ||
    config_frame_.find_first_of(" \t\r\n") != std::string::npos) {
    throw std::invalid_argument(name_ + ".frame_id is invalid");
  }
  bool default_open = false;
  std::vector<std::string> tunnel_ids;
  node->get_parameter(name_ + ".default_open", default_open);
  node->get_parameter(name_ + ".tunnel_ids", tunnel_ids);
  if (tunnel_ids.empty()) {
    throw std::invalid_argument(name_ + ".tunnel_ids must not be empty when enabled");
  }
  std::set<std::string> ids;
  for (const auto & id : tunnel_ids) {
    Gate gate;
    gate.id = id;
    if (gate.id.empty() || !ids.insert(gate.id).second) {
      throw std::invalid_argument("Empty or duplicate tunnel id");
    }
    const std::string key = id + ".polygon_xy";
    declareParameter(key, rclcpp::ParameterValue(std::vector<double>{}));
    std::vector<double> xy;
    node->get_parameter(name_ + "." + key, xy);
    if (xy.size() < 6 || xy.size() % 2 != 0) {
      throw std::invalid_argument(name_ + "." + key + " must contain at least 3 x,y pairs");
    }
    for (std::size_t i = 0; i < xy.size(); i += 2) {
      gate.polygon.push_back({{xy[i], xy[i + 1]}});
    }
    validatePolygon(gate.polygon);
    gate.requested_open = default_open;
    gates_.push_back(std::move(gate));
  }
}

void TunnelGateLayer::onInitialize()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Costmap node expired");
  }
  declareParameter("enabled", rclcpp::ParameterValue(false));
  declareParameter("max_transform_age", rclcpp::ParameterValue(0.5));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".max_transform_age", max_transform_age_);
  if (!std::isfinite(max_transform_age_) || max_transform_age_ <= 0) {
    throw std::invalid_argument("max_transform_age must be positive");
  }
  current_ = !enabled_;
  if (!enabled_) {
    return;
  }
  loadParameters();
  declareParameter("command_topic", rclcpp::ParameterValue(std::string("tunnel_gate/cmd")));
  std::string command_topic;
  node->get_parameter(name_ + ".command_topic", command_topic);
  if (command_topic.empty()) {
    throw std::invalid_argument(name_ + ".command_topic must not be empty");
  }
  command_sub_ = node->create_subscription<Command>(
    command_topic, rclcpp::QoS(10).reliable(),
    std::bind(&TunnelGateLayer::commandCallback, this, std::placeholders::_1));
  state_pub_ = rclcpp::create_publisher<State>(
    node, "tunnel_gate/state", rclcpp::QoS(gates_.size()).reliable().transient_local());
  // Lifecycle state is controlled with the owning Costmap2DROS.
  state_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&TunnelGateLayer::publishStates, this));
}

void TunnelGateLayer::activate()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  active_ = true;
  current_ = !enabled_;
}

void TunnelGateLayer::deactivate()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  active_ = false;
  current_ = !enabled_;
}

void TunnelGateLayer::reset()
{
  // Clear-costmap recovery must not open gates or discard the selected policy.
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (auto & gate : gates_) {
    gate.has_applied = false;
  }
  current_ = !enabled_;
}

void TunnelGateLayer::commandCallback(Command::SharedPtr command)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto reject = [this, &command](const std::string & reason) {
    State state;
    state.tunnel_id = command->tunnel_id;
    state.request_id = command->request_id;
    state.requested_open = command->open;
    state.accepted = false;
    state.reason = reason;
    state_pub_->publish(state);
  };
  if (command->request_id.empty()) {
    reject("empty_request_id");
    return;
  }
  if (!active_) {
    reject("costmap_inactive");
    return;
  }
  const auto gate = std::find_if(
    gates_.begin(), gates_.end(), [&](const Gate & g) { return g.id == command->tunnel_id; });
  if (gate == gates_.end()) {
    reject("unknown_tunnel_id");
    return;
  }
  if (gate->request_id == command->request_id) {
    if (gate->requested_open != command->open) {
      reject("request_id_reused_with_different_state");
    }
    return;
  }
  gate->requested_open = command->open;
  gate->request_id = command->request_id;
  gate->requested_revision = ++revision_;
}

void TunnelGateLayer::updateBounds(
  double robot_x, double robot_y, double, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  cycle_valid_ = false;
  const auto node = node_.lock();
  if (!active_ || !node) {
    current_ = false;
    return;
  }
  try {
    tf2::Transform transform;
    transform.setIdentity();
    if (config_frame_ != layered_costmap_->getGlobalFrameID()) {
      const auto stamped = tf_->lookupTransform(
        layered_costmap_->getGlobalFrameID(), config_frame_, tf2::TimePointZero);
      const rclcpp::Time stamp(stamped.header.stamp, node->get_clock()->get_clock_type());
      const double age = (node->now() - stamp).seconds();
      if (stamp.nanoseconds() != 0 && std::abs(age) > max_transform_age_) {
        throw std::runtime_error("stale_map_transform");
      }
      const auto & q = stamped.transform.rotation;
      const auto & p = stamped.transform.translation;
      const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (
        !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3 || !std::isfinite(p.x) ||
        !std::isfinite(p.y) || !std::isfinite(p.z)) {
        throw std::runtime_error("invalid_map_transform");
      }
      tf2::fromMsg(stamped.transform, transform);
    }
    std::vector<CycleGate> next;
    for (std::size_t i = 0; i < gates_.size(); ++i) {
      CycleGate gate{
        i, {}, gates_[i].requested_open, gates_[i].requested_revision, gates_[i].request_id};
      for (const auto & p : gates_[i].polygon) {
        const auto mapped = transform * tf2::Vector3(p[0], p[1], 0.0);
        gate.polygon.push_back({{mapped.x(), mapped.y()}});
      }
      validatePolygon(gate.polygon);
      next.push_back(std::move(gate));
    }
    cycle_gates_ = std::move(next);
    transform_valid_ = cycle_valid_ = true;
    transform_reason_ = "map_updated";
  } catch (const std::exception & error) {
    // Keep the last projected barriers; never claim a failed transform has applied.
    transform_valid_ = false;
    transform_reason_ = error.what();
    current_ = false;
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 3000, "Tunnel gate transform unavailable: %s",
      error.what());
  }
  if (previous_bounds_) {
    *min_x = std::min(*min_x, previous_min_x_);
    *min_y = std::min(*min_y, previous_min_y_);
    *max_x = std::max(*max_x, previous_max_x_);
    *max_y = std::max(*max_y, previous_max_y_);
  }
  // Include a robot-sized update anchor so off-window gates still get a cycle
  // acknowledgement. This does not add any obstacle at the anchor.
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  double low_x = robot_x - resolution, low_y = robot_y - resolution;
  double high_x = robot_x + resolution, high_y = robot_y + resolution;
  for (const auto & gate : cycle_gates_) {
    for (const auto & p : gate.polygon) {
      low_x = std::min(low_x, p[0] - resolution);
      low_y = std::min(low_y, p[1] - resolution);
      high_x = std::max(high_x, p[0] + resolution);
      high_y = std::max(high_y, p[1] + resolution);
    }
  }
  previous_min_x_ = low_x;
  previous_min_y_ = low_y;
  previous_max_x_ = high_x;
  previous_max_y_ = high_y;
  previous_bounds_ = true;
  *min_x = std::min(*min_x, low_x);
  *min_y = std::min(*min_y, low_y);
  *max_x = std::max(*max_x, high_x);
  *max_y = std::max(*max_y, high_y);
}

bool TunnelGateLayer::intersectsCell(
  const std::vector<Point> & polygon, double x, double y, double half_size)
{
  // Separating-axis test: mark every intersecting grid cell, not just centers.
  for (std::size_t edge = 0; edge < polygon.size() + 2; ++edge) {
    double nx = 1.0, ny = 0.0;
    if (edge == polygon.size() + 1) {
      nx = 0.0;
      ny = 1.0;
    } else if (edge < polygon.size()) {
      const auto & a = polygon[edge];
      const auto & b = polygon[(edge + 1) % polygon.size()];
      nx = -(b[1] - a[1]);
      ny = b[0] - a[0];
    }
    double low = std::numeric_limits<double>::infinity(), high = -low;
    for (const auto & p : polygon) {
      const double projected = nx * p[0] + ny * p[1];
      low = std::min(low, projected);
      high = std::max(high, projected);
    }
    const double center = nx * x + ny * y;
    const double radius = half_size * (std::abs(nx) + std::abs(ny));
    if (high < center - radius - kEpsilon || low > center + radius + kEpsilon) {
      return false;
    }
  }
  return true;
}

void TunnelGateLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!active_) {
    return;
  }
  for (const auto & gate : cycle_gates_) {
    if (gate.open) {
      continue;
    }
    double low_x = std::numeric_limits<double>::infinity(), low_y = low_x;
    double high_x = -low_x, high_y = -low_x;
    for (const auto & p : gate.polygon) {
      low_x = std::min(low_x, p[0]);
      low_y = std::min(low_y, p[1]);
      high_x = std::max(high_x, p[0]);
      high_y = std::max(high_y, p[1]);
    }
    int x0, y0, x1, y1;
    const double resolution = master.getResolution();
    master.worldToMapEnforceBounds(low_x - resolution, low_y - resolution, x0, y0);
    master.worldToMapEnforceBounds(high_x + resolution, high_y + resolution, x1, y1);
    for (int y = std::max(min_j, y0); y < std::min(max_j, y1 + 1); ++y) {
      for (int x = std::max(min_i, x0); x < std::min(max_i, x1 + 1); ++x) {
        double wx, wy;
        master.mapToWorld(x, y, wx, wy);
        if (intersectsCell(gate.polygon, wx, wy, resolution * 0.5)) {
          master.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
  if (cycle_valid_) {
    for (const auto & cycle : cycle_gates_) {
      auto & gate = gates_[cycle.index];
      gate.applied_open = cycle.open;
      gate.applied_revision = cycle.revision;
      gate.applied_request_id = cycle.request_id;
      gate.has_applied = true;
    }
    current_ = true;
  } else {
    current_ = false;
  }
  ++completed_cycle_;
}

void TunnelGateLayer::publishStates()
{
  if (!enabled_ || !state_pub_) {
    return;
  }
  // Same lock order as LayeredCostmap::updateMap: master first, then this layer.
  // Acquiring master here waits for all later layers (including inflation).
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(
    *layered_costmap_->getCostmap()->getMutex());
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!active_ || completed_cycle_ == published_cycle_) {
    return;
  }
  published_cycle_ = completed_cycle_;
  for (const auto & gate : gates_) {
    State state;
    state.tunnel_id = gate.id;
    state.request_id = gate.request_id;
    state.applied_request_id = gate.applied_request_id;
    state.accepted = true;
    state.requested_open = gate.requested_open;
    state.open = gate.applied_open;
    state.requested_revision = gate.requested_revision;
    state.applied_revision = gate.applied_revision;
    state.transform_valid = transform_valid_;
    state.applied = transform_valid_ && gate.has_applied &&
                    gate.requested_revision == gate.applied_revision &&
                    gate.request_id == gate.applied_request_id;
    state.reason = transform_reason_;
    state_pub_->publish(state);
  }
}
}  // namespace pb_nav2_costmap_2d
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::TunnelGateLayer, nav2_costmap_2d::Layer)
