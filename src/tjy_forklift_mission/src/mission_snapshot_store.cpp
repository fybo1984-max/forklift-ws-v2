#include "tjy_forklift_mission/mission_snapshot_store.hpp"

#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/file.h>
#include <sys/types.h>
#include <unistd.h>
#include <utility>

namespace tjy_forklift_mission
{
namespace
{

constexpr std::uint32_t kFormatVersion = 4U;
constexpr std::size_t kMaximumSnapshotBytes = 1024U * 1024U;

std::string system_error(const char * operation)
{
  return std::string(operation) + ": " + std::strerror(errno);
}

const char * operation_name(MissionOperation operation)
{
  switch (operation) {
    case MissionOperation::kNavigate:
      return "navigation";
    case MissionOperation::kPrecisionDock:
      return "precision_docking";
    case MissionOperation::kPickup:
      return "pickup";
    case MissionOperation::kDropoff:
      return "dropoff";
  }
  throw std::invalid_argument("invalid mission operation");
}

const char * mission_state_name(MissionState state)
{
  switch (state) {
    case MissionState::kAwaitingCompletion:
      return "awaiting_completion";
    case MissionState::kOperationalHold:
      return "operational_hold";
    case MissionState::kManualReviewHold:
      return "manual_review_hold";
    case MissionState::kComplete:
      return "complete";
  }
  throw std::invalid_argument("invalid mission state");
}

const char * recovery_boundary_name(RecoveryBoundary boundary)
{
  switch (boundary) {
    case RecoveryBoundary::kReversible:
      return "reversible";
    case RecoveryBoundary::kInsertionInProgress:
      return "insertion_in_progress";
    case RecoveryBoundary::kForkContact:
      return "fork_contact";
    case RecoveryBoundary::kForkInserted:
      return "fork_inserted";
    case RecoveryBoundary::kLiftInProgress:
      return "lift_in_progress";
    case RecoveryBoundary::kFeedbackContradiction:
      return "feedback_contradiction";
    case RecoveryBoundary::kInternalFault:
      return "internal_fault";
  }
  throw std::invalid_argument("invalid recovery boundary");
}

const char * load_state_name(MissionLoadState state)
{
  switch (state) {
    case MissionLoadState::kEmpty:
      return "empty";
    case MissionLoadState::kLoaded:
      return "loaded";
  }
  throw std::invalid_argument("invalid mission load state");
}

MissionOperation parse_operation(const std::string & value)
{
  if (value == "navigation") {
    return MissionOperation::kNavigate;
  }
  if (value == "precision_docking") {
    return MissionOperation::kPrecisionDock;
  }
  if (value == "pickup") {
    return MissionOperation::kPickup;
  }
  if (value == "dropoff") {
    return MissionOperation::kDropoff;
  }
  throw std::invalid_argument("unknown mission operation");
}

MissionState parse_mission_state(const std::string & value)
{
  if (value == "awaiting_completion") {
    return MissionState::kAwaitingCompletion;
  }
  if (value == "operational_hold") {
    return MissionState::kOperationalHold;
  }
  if (value == "manual_review_hold") {
    return MissionState::kManualReviewHold;
  }
  if (value == "complete") {
    return MissionState::kComplete;
  }
  throw std::invalid_argument("unknown mission state");
}

RecoveryBoundary parse_recovery_boundary(const std::string & value)
{
  if (value == "reversible") {
    return RecoveryBoundary::kReversible;
  }
  if (value == "insertion_in_progress") {
    return RecoveryBoundary::kInsertionInProgress;
  }
  if (value == "fork_contact") {
    return RecoveryBoundary::kForkContact;
  }
  if (value == "fork_inserted") {
    return RecoveryBoundary::kForkInserted;
  }
  if (value == "lift_in_progress") {
    return RecoveryBoundary::kLiftInProgress;
  }
  if (value == "feedback_contradiction") {
    return RecoveryBoundary::kFeedbackContradiction;
  }
  if (value == "internal_fault") {
    return RecoveryBoundary::kInternalFault;
  }
  throw std::invalid_argument("unknown recovery boundary");
}

MissionLoadState parse_load_state(const std::string & value)
{
  if (value == "empty") {
    return MissionLoadState::kEmpty;
  }
  if (value == "loaded") {
    return MissionLoadState::kLoaded;
  }
  throw std::invalid_argument("unknown mission load state");
}

void require_exact_keys(
  const YAML::Node & node, const std::set<std::string> & expected,
  const std::string & path)
{
  if (!node || !node.IsMap() || node.size() != expected.size()) {
    throw std::invalid_argument(path + " has missing or extra fields");
  }
  for (const auto & item : node) {
    if (!item.first.IsScalar() ||
      expected.count(item.first.as<std::string>()) == 0U)
    {
      throw std::invalid_argument(path + " contains an unknown field");
    }
  }
}

std::string serialize(const MissionSnapshot & snapshot)
{
  if (snapshot.plan.empty() || snapshot.task_epoch == 0U ||
    snapshot.current_step > snapshot.plan.size() ||
    (snapshot.state == MissionState::kComplete &&
    snapshot.current_step != snapshot.plan.size()) ||
    (snapshot.state != MissionState::kComplete &&
    snapshot.current_step >= snapshot.plan.size()))
  {
    throw std::invalid_argument("snapshot shape is invalid");
  }
  MissionCycle validator(snapshot.plan);
  if (!validator.restore(snapshot)) {
    throw std::invalid_argument("snapshot state contradicts its mission plan");
  }
  if (snapshot.carried_pallet_geometry.has_value()) {
    const auto & geometry = *snapshot.carried_pallet_geometry;
    if (snapshot.load_state != MissionLoadState::kLoaded ||
      geometry.insertion_action_token == 0U || !std::isfinite(geometry.face_x_m) ||
      !std::isfinite(geometry.face_y_m) || !std::isfinite(geometry.face_yaw_rad))
    {
      throw std::invalid_argument("snapshot has invalid retained pallet geometry");
    }
  }

  if (snapshot.dropoff_alignment_retry &&
    (snapshot.current_step >= snapshot.plan.size() ||
    snapshot.plan[snapshot.current_step].operation != MissionOperation::kDropoff ||
    snapshot.load_state != MissionLoadState::kLoaded ||
    snapshot.recovery_boundary != RecoveryBoundary::kReversible ||
    snapshot.action_progress < 1U || snapshot.action_progress > 3U))
  {
    throw std::invalid_argument("dropoff alignment retry contradicts pre-contact checkpoint");
  }

  YAML::Emitter output;
  output << YAML::BeginMap;
  output << YAML::Key << "format_version" << YAML::Value << kFormatVersion;
  if (snapshot.dropoff_alignment_retry) {
    output << YAML::Key << "dropoff_alignment_retry" << YAML::Value << true;
  }
  output << YAML::Key << "current_step" << YAML::Value << snapshot.current_step;
  output << YAML::Key << "action_progress" << YAML::Value << snapshot.action_progress;
  output << YAML::Key << "task_epoch" << YAML::Value << snapshot.task_epoch;
  output << YAML::Key << "revision" << YAML::Value << snapshot.revision;
  output << YAML::Key << "state" << YAML::Value << mission_state_name(snapshot.state);
  output << YAML::Key << "recovery_boundary" << YAML::Value <<
    recovery_boundary_name(snapshot.recovery_boundary);
  output << YAML::Key << "load_state" << YAML::Value <<
    load_state_name(snapshot.load_state);
  if (snapshot.carried_pallet_geometry.has_value()) {
    const auto & geometry = *snapshot.carried_pallet_geometry;
    output << YAML::Key << "carried_pallet_geometry" << YAML::Value << YAML::BeginMap;
    output << YAML::Key << "insertion_action_token" << YAML::Value <<
      geometry.insertion_action_token;
    output << YAML::Key << "face_x_m" << YAML::Value << geometry.face_x_m;
    output << YAML::Key << "face_y_m" << YAML::Value << geometry.face_y_m;
    output << YAML::Key << "face_yaw_rad" << YAML::Value << geometry.face_yaw_rad;
    output << YAML::EndMap;
  }
  output << YAML::Key << "plan" << YAML::Value << YAML::BeginSeq;
  for (const auto & step : snapshot.plan) {
    if (step.station_id == 0U) {
      throw std::invalid_argument("snapshot plan contains station zero");
    }
    output << YAML::BeginMap;
    output << YAML::Key << "station_id" << YAML::Value << step.station_id;
    output << YAML::Key << "operation" << YAML::Value <<
      operation_name(step.operation);
    output << YAML::EndMap;
  }
  output << YAML::EndSeq << YAML::EndMap;
  if (!output.good()) {
    throw std::runtime_error("snapshot serialization failed");
  }
  return output.c_str();
}

MissionSnapshot parse(const std::string & text)
{
  const auto root = YAML::Load(text);
  const auto version = root["format_version"].as<std::uint32_t>();
  if (version == 2U) {
    require_exact_keys(
      root,
      {"format_version", "current_step", "task_epoch", "revision", "state",
        "recovery_boundary", "load_state", "plan"},
      "snapshot");
  } else if (version == 3U || version == kFormatVersion) {
    std::set<std::string> keys{
      "format_version", "current_step", "action_progress", "task_epoch", "revision",
      "state", "recovery_boundary", "load_state", "plan"};
    if (version == kFormatVersion && root["carried_pallet_geometry"]) {
      keys.insert("carried_pallet_geometry");
    }
    if (version == kFormatVersion && root["dropoff_alignment_retry"]) {
      keys.insert("dropoff_alignment_retry");
    }
    require_exact_keys(root, keys, "snapshot");
  } else {
    throw std::invalid_argument("unsupported snapshot format version");
  }

  MissionSnapshot snapshot;
  if (root["dropoff_alignment_retry"]) {
    snapshot.dropoff_alignment_retry = root["dropoff_alignment_retry"].as<bool>();
  }
  snapshot.current_step = root["current_step"].as<std::size_t>();
  snapshot.action_progress = version == 2U ? 0U :
    root["action_progress"].as<std::uint32_t>();
  snapshot.task_epoch = root["task_epoch"].as<std::uint64_t>();
  snapshot.revision = root["revision"].as<std::uint64_t>();
  snapshot.state = parse_mission_state(root["state"].as<std::string>());
  snapshot.recovery_boundary = parse_recovery_boundary(
    root["recovery_boundary"].as<std::string>());
  snapshot.load_state = parse_load_state(root["load_state"].as<std::string>());
  if (const auto geometry = root["carried_pallet_geometry"]) {
    require_exact_keys(geometry,
      {"insertion_action_token", "face_x_m", "face_y_m", "face_yaw_rad"},
      "snapshot.carried_pallet_geometry");
    snapshot.carried_pallet_geometry = CarriedPalletGeometry{
      geometry["insertion_action_token"].as<std::uint64_t>(),
      geometry["face_x_m"].as<double>(), geometry["face_y_m"].as<double>(),
      geometry["face_yaw_rad"].as<double>()};
  }
  const auto plan = root["plan"];
  if (!plan || !plan.IsSequence() || plan.size() == 0U) {
    throw std::invalid_argument("snapshot plan must be a nonempty sequence");
  }
  snapshot.plan.reserve(plan.size());
  for (std::size_t index = 0; index < plan.size(); ++index) {
    require_exact_keys(plan[index], {"station_id", "operation"}, "snapshot.plan");
    MissionStep step;
    step.station_id = plan[index]["station_id"].as<std::uint32_t>();
    step.operation = parse_operation(plan[index]["operation"].as<std::string>());
    if (step.station_id == 0U) {
      throw std::invalid_argument("snapshot plan contains station zero");
    }
    snapshot.plan.push_back(step);
  }
  // Format 4 adds an absolute transport-height check before loaded navigation.
  // Preserve the action represented by every older nonzero dropoff checkpoint.
  if (version < kFormatVersion && snapshot.current_step < snapshot.plan.size() &&
    snapshot.plan[snapshot.current_step].operation == MissionOperation::kDropoff &&
    snapshot.action_progress > 0U)
  {
    if (snapshot.action_progress == std::numeric_limits<std::uint32_t>::max()) {
      throw std::invalid_argument("legacy dropoff progress overflows during migration");
    }
    ++snapshot.action_progress;
  }
  // Reuse the serializer's complete/active shape checks without accepting or
  // mutating a mission. The result bytes are intentionally discarded.
  static_cast<void>(serialize(snapshot));
  return snapshot;
}

bool write_all(int descriptor, const std::string & bytes, std::string * error)
{
  std::size_t offset = 0U;
  while (offset < bytes.size()) {
    const auto written = ::write(
      descriptor, bytes.data() + offset, bytes.size() - offset);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      *error = system_error("write snapshot");
      return false;
    }
    if (written == 0) {
      *error = "write snapshot: zero-byte write";
      return false;
    }
    offset += static_cast<std::size_t>(written);
  }
  return true;
}

SnapshotSaveResult save_snapshot(
  const std::filesystem::path & path, const MissionSnapshot & snapshot,
  bool replace_existing) noexcept
{
  std::string bytes;
  try {
    bytes = serialize(snapshot);
  } catch (const std::exception & error) {
    return {SnapshotSaveStatus::kFailedBeforeCommit, error.what()};
  }
  if (bytes.size() > kMaximumSnapshotBytes) {
    return {SnapshotSaveStatus::kFailedBeforeCommit, "snapshot exceeds 1 MiB safety bound"};
  }

  const auto parent = path.parent_path().empty() ? std::filesystem::path{"."} :
    path.parent_path();
  const int directory = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (directory < 0) {
    return {SnapshotSaveStatus::kFailedBeforeCommit, system_error("open snapshot directory")};
  }
  const std::string target_name = path.filename().string();
  std::string temporary_name;
  int file = -1;
  for (std::uint32_t attempt = 0U; attempt < 64U; ++attempt) {
    temporary_name = target_name + ".tmp." +
      std::to_string(static_cast<long long>(::getpid())) + "." +
      std::to_string(attempt);
    file = ::openat(
      directory, temporary_name.c_str(),
      O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (file >= 0 || errno != EEXIST) {
      break;
    }
  }
  if (file < 0) {
    const auto detail = system_error("create snapshot temporary file");
    ::close(directory);
    return {SnapshotSaveStatus::kFailedBeforeCommit, detail};
  }

  std::string detail;
  const bool written = write_all(file, bytes, &detail);
  const bool synced = written && ::fsync(file) == 0;
  if (written && !synced) {
    detail = system_error("fsync snapshot temporary file");
  }
  if (::close(file) != 0 && written && synced) {
    detail = system_error("close snapshot temporary file");
  }
  if (!written || !synced || !detail.empty()) {
    ::unlinkat(directory, temporary_name.c_str(), 0);
    ::close(directory);
    return {SnapshotSaveStatus::kFailedBeforeCommit, detail};
  }

  int commit_result = 0;
  if (replace_existing) {
    commit_result = ::renameat(
      directory, temporary_name.c_str(), directory, target_name.c_str());
  } else {
    // 同目录硬链接提供原子的“不存在才创建”语义；EEXIST时保留原文件。
    commit_result = ::linkat(
      directory, temporary_name.c_str(), directory, target_name.c_str(), 0);
  }
  if (commit_result != 0) {
    detail = errno == EEXIST && !replace_existing ?
      "mission snapshot already exists; refusing to overwrite" :
      system_error(replace_existing ? "commit snapshot rename" : "commit initial snapshot link");
    ::unlinkat(directory, temporary_name.c_str(), 0);
    ::close(directory);
    return {SnapshotSaveStatus::kFailedBeforeCommit, detail};
  }
  if (!replace_existing && ::unlinkat(directory, temporary_name.c_str(), 0) != 0) {
    detail = system_error("remove initial snapshot temporary link");
    ::close(directory);
    return {SnapshotSaveStatus::kCommittedDurabilityUncertain, detail};
  }
  if (::fsync(directory) != 0) {
    detail = system_error("fsync snapshot directory after commit");
    ::close(directory);
    return {SnapshotSaveStatus::kCommittedDurabilityUncertain, detail};
  }
  if (::close(directory) != 0) {
    return {
      SnapshotSaveStatus::kCommittedDurabilityUncertain,
      system_error("close snapshot directory after commit")};
  }
  return {SnapshotSaveStatus::kCommitted, {}};
}

}  // namespace

MissionSnapshotStore::MissionSnapshotStore(std::filesystem::path path)
: path_(std::move(path))
{
  if (path_.empty() || path_.filename().empty()) {
    throw std::invalid_argument("mission snapshot path must name a file");
  }
}

MissionSnapshotWriteLock::MissionSnapshotWriteLock(const std::filesystem::path & snapshot_path)
{
  const auto parent = snapshot_path.parent_path().empty() ?
    std::filesystem::path{"."} : snapshot_path.parent_path();
  descriptor_ = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (descriptor_ < 0) {throw std::runtime_error(system_error("open mission directory"));}
  if (::flock(descriptor_, LOCK_EX | LOCK_NB) != 0) {
    const auto detail = system_error("mission snapshot already in use or lock unavailable");
    ::close(descriptor_);
    descriptor_ = -1;
    throw std::runtime_error(detail);
  }
}

MissionSnapshotWriteLock::~MissionSnapshotWriteLock()
{
  if (descriptor_ >= 0) {::close(descriptor_);}
}

SnapshotSaveResult MissionSnapshotStore::save(
  const MissionSnapshot & snapshot) const noexcept
{
  return save_snapshot(path_, snapshot, true);
}

SnapshotSaveResult MissionSnapshotStore::save_if_absent(
  const MissionSnapshot & snapshot) const noexcept
{
  return save_snapshot(path_, snapshot, false);
}

SnapshotLoadResult MissionSnapshotStore::load() const noexcept
{
  const int file = ::open(path_.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (file < 0) {
    if (errno == ENOENT) {
      return {SnapshotLoadStatus::kNotFound, std::nullopt, "snapshot not found"};
    }
    return {SnapshotLoadStatus::kIoError, std::nullopt, system_error("open snapshot")};
  }
  struct stat metadata {};
  if (::fstat(file, &metadata) != 0) {
    const auto detail = system_error("inspect snapshot");
    ::close(file);
    return {SnapshotLoadStatus::kIoError, std::nullopt, detail};
  }
  if (!S_ISREG(metadata.st_mode) || metadata.st_size < 0 ||
    static_cast<std::uint64_t>(metadata.st_size) > kMaximumSnapshotBytes)
  {
    ::close(file);
    return {
      SnapshotLoadStatus::kInvalid, std::nullopt,
      "snapshot is not a bounded regular file"};
  }
  std::string bytes(static_cast<std::size_t>(metadata.st_size), '\0');
  std::size_t offset = 0U;
  while (offset < bytes.size()) {
    const auto received = ::read(file, bytes.data() + offset, bytes.size() - offset);
    if (received < 0 && errno == EINTR) {
      continue;
    }
    if (received <= 0) {
      const auto detail = received == 0 ?
        "snapshot truncated while reading" : system_error("read snapshot");
      ::close(file);
      return {SnapshotLoadStatus::kIoError, std::nullopt, detail};
    }
    offset += static_cast<std::size_t>(received);
  }
  if (::close(file) != 0) {
    return {SnapshotLoadStatus::kIoError, std::nullopt, system_error("close snapshot")};
  }
  try {
    return {SnapshotLoadStatus::kLoaded, parse(bytes), {}};
  } catch (const std::exception & error) {
    return {SnapshotLoadStatus::kInvalid, std::nullopt, error.what()};
  }
}

std::filesystem::path MissionSnapshotStore::manual_reset_backup_path(
  const MissionSnapshot & expected) const
{
  return path_.string() + ".before-manual-reset.e" + std::to_string(expected.task_epoch) +
         ".r" + std::to_string(expected.revision) + ".yaml";
}

SnapshotSaveResult MissionSnapshotStore::save_manual_reset(
  const MissionSnapshot & expected, const MissionSnapshot & replacement) const noexcept
{
  try {
    const auto current = load();
    if (!current.snapshot.has_value() || serialize(*current.snapshot) != serialize(expected)) {
      return {SnapshotSaveStatus::kFailedBeforeCommit, "snapshot changed; preview again"};
    }
    // 先校验候选，避免非法候选留下看似已执行的恢复备份。
    static_cast<void>(serialize(replacement));
    const auto backup = MissionSnapshotStore(manual_reset_backup_path(expected)).save_if_absent(expected);
    if (backup.status != SnapshotSaveStatus::kCommitted) {
      return {SnapshotSaveStatus::kFailedBeforeCommit, "backup not durable: " + backup.detail};
    }
    return save(replacement);
  } catch (const std::exception & error) {
    return {SnapshotSaveStatus::kFailedBeforeCommit, error.what()};
  }
}

const std::filesystem::path & MissionSnapshotStore::path() const noexcept
{
  return path_;
}

}  // namespace tjy_forklift_mission
