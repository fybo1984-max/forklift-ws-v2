#ifndef TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_CORE_HPP_
#define TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_CORE_HPP_

#include <chrono>

namespace tjy_forklift_bringup
{

enum class KeyboardCommandKind
{
  kPark,
  kBaseMotion,
  kSteeringPreparation,
};

struct KeyboardTeleopConfig
{
  // SI units，坐标系与vehicle.yaml一致：+x朝红色车头，+yaw逆时针。
  double speed_mps{};
  double wheelbase_m{};
  double steering_limit_rad{};
  std::chrono::steady_clock::duration deadman_timeout{};
};

struct KeyboardCommand
{
  KeyboardCommandKind kind{KeyboardCommandKind::kPark};
  double linear_x_mps{};
  double angular_z_rad_s{};
  double steering_target_rad{};
};

// 键盘仅生成低速运动意图，不接触CAN。持续运动依赖终端自动重复W/S；
// 输入中断超过deadman_timeout后自动回到PARK。
class KeyboardTeleopCore final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit KeyboardTeleopCore(KeyboardTeleopConfig config);

  // 返回true表示按键已被识别。Q只请求安全退出，退出前仍先生成PARK。
  bool handle_key(char key, TimePoint now) noexcept;
  KeyboardCommand command(TimePoint now) noexcept;
  void force_park() noexcept;

  bool quit_requested() const noexcept;
  double steering_target_rad() const noexcept;

private:
  KeyboardTeleopConfig config_;
  double linear_x_mps_{};
  double steering_target_rad_{};
  bool steering_preparation_requested_{false};
  bool quit_requested_{false};
  TimePoint last_motion_key_{};
  bool motion_key_seen_{false};
};

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_CORE_HPP_
