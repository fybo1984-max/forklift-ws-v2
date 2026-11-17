#ifndef TJY_FORKLIFT_BRINGUP__LIVE_TEST_ENVELOPE_RECORD_HPP_
#define TJY_FORKLIFT_BRINGUP__LIVE_TEST_ENVELOPE_RECORD_HPP_

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose2_d.hpp"

#include "tjy_forklift_docking/constrained_retreat_executor.hpp"

namespace tjy_forklift_bringup
{

enum class LiveTestScope
{
  kParkOnly,
  kMotionAcceptance,
  kProduction,
};

struct ReviewedPickupRetreat
{
  std::uint64_t snapshot_epoch{};
  std::uint64_t snapshot_revision{};
  std::string frame_id;
  tjy_forklift_docking::ObservedRetreatSegment path;
  geometry_msgs::msg::Pose2D carried_face;
  double observed_fork_height_m{};
  bool physical_state_confirmed{};
  std::string evidence_record;
};

struct ReviewedCarriedPallet
{
  std::uint64_t snapshot_epoch{};
  std::uint64_t snapshot_revision{};
  std::uint64_t insertion_action_token{};
  geometry_msgs::msg::Pose2D carried_face;
  bool physical_state_confirmed{};
  std::string evidence_record;
};

struct ReviewedWithdrawal
{
  std::uint64_t snapshot_epoch{};
  std::uint64_t snapshot_revision{};
  double completed_m{};
  geometry_msgs::msg::Pose2D current_face;
  double observed_fork_height_m{};
  bool pallet_grounded{};
  std::string evidence_record;
  std::optional<double> travel_target_m{};
};

struct LiveTestEnvelopeRecord
{
  LiveTestScope scope{LiveTestScope::kProduction};
  std::string test_id;
  std::string vehicle_state;
  std::string rollback_point;
  bool explicitly_approved{};
  bool single_writer_verified{};
  bool operator_attending_estop{};
  bool rollback_point_recorded{};
  std::uint64_t revision{};
  std::optional<ReviewedPickupRetreat> pickup_retreat_resume;
  std::optional<ReviewedCarriedPallet> carried_pallet_seed;
  std::optional<ReviewedWithdrawal> withdrawal_resume;
};

// 现场记录不是日常调参文件。它只证明本次有人值守、唯一写入者和回退点，
// 可附当前快照绑定的已完成取货复核事实，供同一任务执行器复核运输高度后退离。
// 速度与控制参数仍来自三份YAML，Owner和Safety仍独立裁决运动输出。
LiveTestEnvelopeRecord load_live_test_envelope_record(
  const std::filesystem::path & path);

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__LIVE_TEST_ENVELOPE_RECORD_HPP_
