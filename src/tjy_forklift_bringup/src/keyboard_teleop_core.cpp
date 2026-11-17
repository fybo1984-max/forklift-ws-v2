#include "tjy_forklift_bringup/keyboard_teleop_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tjy_forklift_bringup
{

KeyboardTeleopCore::KeyboardTeleopCore(KeyboardTeleopConfig config)
: config_(config)
{
  if (!std::isfinite(config_.speed_mps) || config_.speed_mps <= 0.0 ||
    !std::isfinite(config_.wheelbase_m) || config_.wheelbase_m <= 0.0 ||
    !std::isfinite(config_.steering_limit_rad) || config_.steering_limit_rad <= 0.0 ||
    config_.deadman_timeout <= std::chrono::steady_clock::duration::zero())
  {
    throw std::invalid_argument("keyboard teleop configuration is invalid");
  }
}

bool KeyboardTeleopCore::handle_key(char key, TimePoint now) noexcept
{
  switch (key) {
    case 'w':
    case 'W':
      linear_x_mps_ = config_.speed_mps;
      steering_preparation_requested_ = false;
      last_motion_key_ = now;
      motion_key_seen_ = true;
      return true;
    case 's':
    case 'S':
      linear_x_mps_ = -config_.speed_mps;
      steering_preparation_requested_ = false;
      last_motion_key_ = now;
      motion_key_seen_ = true;
      return true;
    case 'a':
    case 'A':
      // 九个等分覆盖vehicle.yaml中的完整普通转向范围，不增加现场参数。
      steering_target_rad_ = std::min(
        config_.steering_limit_rad,
        steering_target_rad_ + config_.steering_limit_rad / 9.0);
      steering_preparation_requested_ = linear_x_mps_ == 0.0;
      if (linear_x_mps_ != 0.0) {
        last_motion_key_ = now;
      }
      return true;
    case 'd':
    case 'D':
      steering_target_rad_ = std::max(
        -config_.steering_limit_rad,
        steering_target_rad_ - config_.steering_limit_rad / 9.0);
      steering_preparation_requested_ = linear_x_mps_ == 0.0;
      if (linear_x_mps_ != 0.0) {
        last_motion_key_ = now;
      }
      return true;
    case 'c':
    case 'C':
      steering_target_rad_ = 0.0;
      steering_preparation_requested_ = linear_x_mps_ == 0.0;
      if (linear_x_mps_ != 0.0) {
        last_motion_key_ = now;
      }
      return true;
    case ' ':
    case 'k':
    case 'K':
      force_park();
      return true;
    case 'q':
    case 'Q':
      force_park();
      quit_requested_ = true;
      return true;
    default:
      return false;
  }
}

KeyboardCommand KeyboardTeleopCore::command(TimePoint now) noexcept
{
  if (motion_key_seen_ && linear_x_mps_ != 0.0 &&
    now - last_motion_key_ > config_.deadman_timeout)
  {
    force_park();
  }
  if (linear_x_mps_ != 0.0) {
    return {
      KeyboardCommandKind::kBaseMotion,
      linear_x_mps_,
      linear_x_mps_ * std::tan(steering_target_rad_) / config_.wheelbase_m,
      steering_target_rad_};
  }
  if (steering_preparation_requested_) {
    return {
      KeyboardCommandKind::kSteeringPreparation, 0.0, 0.0,
      steering_target_rad_};
  }
  return {};
}

void KeyboardTeleopCore::force_park() noexcept
{
  linear_x_mps_ = 0.0;
  steering_preparation_requested_ = false;
  motion_key_seen_ = false;
}

bool KeyboardTeleopCore::quit_requested() const noexcept
{
  return quit_requested_;
}

double KeyboardTeleopCore::steering_target_rad() const noexcept
{
  return steering_target_rad_;
}

}  // namespace tjy_forklift_bringup
