#pragma once

#include <cstdint>

#include "rmoss_gz_base/hardware_interface.hpp"

namespace rmoss_gz_base
{
class FoldController
{
public:
  FoldController(Actuator<double>::SharedPtr actuator, double unfolded, double folded,
    double tolerance);

  void command(std::uint8_t posture);
  std::uint8_t posture_state(double position) const;

private:
  Actuator<double>::SharedPtr actuator_;
  double unfolded_;
  double folded_;
  double tolerance_;
};
}  // namespace rmoss_gz_base
