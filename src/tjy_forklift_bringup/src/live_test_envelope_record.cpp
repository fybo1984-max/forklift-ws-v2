#include "tjy_forklift_bringup/live_test_envelope_record.hpp"

#include <set>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace tjy_forklift_bringup
{
namespace
{

std::string required_text(const YAML::Node & root, const char * key)
{
  const auto node = root[key];
  if (!node || !node.IsScalar()) {
    throw std::invalid_argument(std::string("现场记录缺少字段: ") + key);
  }
  const auto value = node.as<std::string>();
  if (value.empty() || value.size() > 512U) {
    throw std::invalid_argument(std::string("现场记录文本无效: ") + key);
  }
  return value;
}

bool required_true(const YAML::Node & root, const char * key)
{
  const auto node = root[key];
  if (!node || !node.IsScalar() || !node.as<bool>()) {
    throw std::invalid_argument(std::string("现场门禁未确认: ") + key);
  }
  return true;
}

tjy_forklift_config::Pose2d required_pose(const YAML::Node & node)
{
  if (!node.IsSequence() || node.size() != 3U) {
    throw std::invalid_argument("复核路径位姿必须是map中的[x米,y米,yaw弧度]");
  }
  const tjy_forklift_config::Pose2d pose{
    node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
  if (!std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
    !std::isfinite(pose.yaw_rad) || std::abs(pose.yaw_rad) > 3.14159265358979323846)
  {
    throw std::invalid_argument("复核路径位姿无效");
  }
  return pose;
}

}  // namespace

LiveTestEnvelopeRecord load_live_test_envelope_record(
  const std::filesystem::path & path)
{
  if (!path.is_absolute() || !std::filesystem::is_regular_file(path)) {
    throw std::invalid_argument("现场记录必须是已存在的绝对路径普通文件");
  }
  const auto root = YAML::LoadFile(path.string());
  if (!root.IsMap()) {
    throw std::invalid_argument("现场记录必须是YAML映射");
  }
  std::set<std::string> expected{
    "schema_version", "scope", "test_id", "vehicle_state",
    "rollback_point", "explicitly_approved", "single_writer_verified",
    "operator_attending_estop", "rollback_point_recorded", "revision"};
  if (root["pickup_retreat_resume"]) {expected.insert("pickup_retreat_resume");}
  if (root["carried_pallet_seed"]) {expected.insert("carried_pallet_seed");}
  if (root["withdrawal_resume"]) {expected.insert("withdrawal_resume");}
  std::set<std::string> actual;
  for (const auto & entry : root) {
    actual.insert(entry.first.as<std::string>());
  }
  if (actual != expected || root.size() != actual.size() || root["schema_version"].as<int>() != 2) {
    throw std::invalid_argument("现场记录字段或版本不符合生产契约");
  }

  LiveTestEnvelopeRecord output;
  const auto scope = required_text(root, "scope");
  if (scope == "park_only") {
    output.scope = LiveTestScope::kParkOnly;
  } else if (scope == "motion_acceptance") {
    output.scope = LiveTestScope::kMotionAcceptance;
  } else if (scope == "production") {
    output.scope = LiveTestScope::kProduction;
  } else {
    throw std::invalid_argument(
            "现场记录scope必须是park_only、motion_acceptance或production");
  }
  output.test_id = required_text(root, "test_id");
  output.vehicle_state = required_text(root, "vehicle_state");
  output.rollback_point = required_text(root, "rollback_point");
  output.explicitly_approved = required_true(root, "explicitly_approved");
  output.single_writer_verified = required_true(root, "single_writer_verified");
  output.operator_attending_estop = required_true(root, "operator_attending_estop");
  output.rollback_point_recorded = required_true(root, "rollback_point_recorded");
  output.revision = root["revision"].as<std::uint64_t>();
  if (output.revision == 0U) {
    throw std::invalid_argument("现场记录revision必须大于0");
  }
  if (const auto review = root["pickup_retreat_resume"]) {
    const std::set<std::string> review_keys{
      "snapshot_epoch", "snapshot_revision", "frame_id", "insertion_action_token",
      "entry_pose", "inserted_pose", "carried_face", "observed_fork_height_m",
      "physical_state_confirmed", "evidence_record"};
    std::set<std::string> keys;
    if (!review.IsMap()) {throw std::invalid_argument("取货退离复核必须是映射");}
    for (const auto & entry : review) {keys.insert(entry.first.as<std::string>());}
    keys.erase("travel_target_m");
    if (keys != review_keys || review.size() != keys.size() + (review["travel_target_m"] ? 1U : 0U) ||
      output.scope != LiveTestScope::kProduction)
    {
      throw std::invalid_argument("取货退离复核字段或scope无效");
    }
    ReviewedPickupRetreat parsed;
    parsed.snapshot_epoch = review["snapshot_epoch"].as<std::uint64_t>();
    parsed.snapshot_revision = review["snapshot_revision"].as<std::uint64_t>();
    parsed.frame_id = required_text(review, "frame_id");
    parsed.path.insertion = {
      parsed.snapshot_epoch, review["insertion_action_token"].as<std::uint64_t>()};
    parsed.path.entry_pose = required_pose(review["entry_pose"]);
    parsed.path.inserted_pose = required_pose(review["inserted_pose"]);
    if (review["travel_target_m"]) {
      parsed.path.travel_target_m = review["travel_target_m"].as<double>();
      if (!std::isfinite(*parsed.path.travel_target_m) || *parsed.path.travel_target_m <= 0.0) {
        throw std::invalid_argument("取货退离总行程必须为有限正数");
      }
    }
    const auto face = required_pose(review["carried_face"]);
    parsed.carried_face.x = face.x_m;
    parsed.carried_face.y = face.y_m;
    parsed.carried_face.theta = face.yaw_rad;
    parsed.observed_fork_height_m = review["observed_fork_height_m"].as<double>();
    parsed.physical_state_confirmed = required_true(review, "physical_state_confirmed");
    parsed.evidence_record = required_text(review, "evidence_record");
    if (parsed.snapshot_epoch == 0U || parsed.snapshot_revision == 0U ||
      parsed.path.insertion.action_token == 0U ||
      parsed.path.insertion.action_token > std::numeric_limits<std::uint64_t>::max() - 2U ||
      !std::isfinite(parsed.observed_fork_height_m) || parsed.observed_fork_height_m <= 0.0)
    {
      throw std::invalid_argument("取货退离复核身份或高度无效");
    }
    output.pickup_retreat_resume = std::move(parsed);
  }
  if (const auto seed = root["carried_pallet_seed"]) {
    std::set<std::string> keys;
    if (!seed.IsMap() || output.scope != LiveTestScope::kProduction ||
      output.pickup_retreat_resume.has_value())
    {
      throw std::invalid_argument("载货几何复核必须独立用于生产任务恢复");
    }
    for (const auto & entry : seed) {keys.insert(entry.first.as<std::string>());}
    const std::set<std::string> seed_keys{
      "snapshot_epoch", "snapshot_revision", "insertion_action_token", "carried_face",
      "physical_state_confirmed", "evidence_record"};
    if (keys != seed_keys || seed.size() != keys.size()) {
      throw std::invalid_argument("载货几何复核字段无效");
    }
    ReviewedCarriedPallet parsed;
    parsed.snapshot_epoch = seed["snapshot_epoch"].as<std::uint64_t>();
    parsed.snapshot_revision = seed["snapshot_revision"].as<std::uint64_t>();
    parsed.insertion_action_token = seed["insertion_action_token"].as<std::uint64_t>();
    const auto face = required_pose(seed["carried_face"]);
    parsed.carried_face.x = face.x_m;
    parsed.carried_face.y = face.y_m;
    parsed.carried_face.theta = face.yaw_rad;
    parsed.physical_state_confirmed = required_true(seed, "physical_state_confirmed");
    parsed.evidence_record = required_text(seed, "evidence_record");
    if (parsed.snapshot_epoch == 0U || parsed.snapshot_revision == 0U ||
      parsed.insertion_action_token == 0U)
    {
      throw std::invalid_argument("载货几何复核身份无效");
    }
    output.carried_pallet_seed = std::move(parsed);
  }
  if (const auto review = root["withdrawal_resume"]) {
    const std::set<std::string> expected_keys{
      "snapshot_epoch", "snapshot_revision", "completed_m", "current_face",
      "observed_fork_height_m", "pallet_grounded", "evidence_record"};
    std::set<std::string> keys;
    if (!review.IsMap() || output.scope != LiveTestScope::kProduction ||
      output.pickup_retreat_resume.has_value() || output.carried_pallet_seed.has_value())
    {
      throw std::invalid_argument("抽叉复核必须独立绑定生产任务");
    }
    for (const auto & entry : review) {keys.insert(entry.first.as<std::string>());}
    keys.erase("travel_target_m");
    if (keys != expected_keys || review.size() != keys.size() + (review["travel_target_m"] ? 1U : 0U)) {
      throw std::invalid_argument("抽叉复核字段无效");
    }
    ReviewedWithdrawal parsed;
    parsed.snapshot_epoch = review["snapshot_epoch"].as<std::uint64_t>();
    parsed.snapshot_revision = review["snapshot_revision"].as<std::uint64_t>();
    parsed.completed_m = review["completed_m"].as<double>();
    if (review["travel_target_m"]) {
      parsed.travel_target_m = review["travel_target_m"].as<double>();
      if (!std::isfinite(*parsed.travel_target_m) || *parsed.travel_target_m <= 0.0) {
        throw std::invalid_argument("抽叉总行程必须为有限正数");
      }
    }
    const auto face = required_pose(review["current_face"]);
    parsed.current_face.x = face.x_m;
    parsed.current_face.y = face.y_m;
    parsed.current_face.theta = face.yaw_rad;
    parsed.observed_fork_height_m = review["observed_fork_height_m"].as<double>();
    parsed.pallet_grounded = required_true(review, "pallet_grounded");
    parsed.evidence_record = required_text(review, "evidence_record");
    if (parsed.snapshot_epoch == 0U || parsed.snapshot_revision == 0U ||
      !std::isfinite(parsed.completed_m) || parsed.completed_m <= 0.0 ||
      !std::isfinite(parsed.observed_fork_height_m))
    {
      throw std::invalid_argument("抽叉复核身份、行程或高度无效");
    }
    output.withdrawal_resume = std::move(parsed);
  }
  return output;
}

}  // namespace tjy_forklift_bringup
