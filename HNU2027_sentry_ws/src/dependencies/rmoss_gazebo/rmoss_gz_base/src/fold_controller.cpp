#include "rmoss_gz_base/fold_controller.hpp"

#include <cmath>
#include <utility>

namespace rmoss_gz_base
{
FoldController::FoldController(Actuator<double>::SharedPtr actuator, double unfolded,
  double folded, double tolerance)
: actuator_(std::move(actuator)), unfolded_(unfolded), folded_(folded), tolerance_(tolerance)
{
}

void FoldController::command(std::uint8_t posture)
{
  if (posture == 0) {
    actuator_->set(unfolded_);
  } else if (posture == 1) {
    actuator_->set(folded_);
  }
}

std::uint8_t FoldController::posture_state(double position) const
{
  if (std::abs(position - unfolded_) <= tolerance_) {
    return 0;
  }
  if (std::abs(position - folded_) <= tolerance_) {
    return 1;
  }
  return 2;
}
}  // namespace rmoss_gz_base
