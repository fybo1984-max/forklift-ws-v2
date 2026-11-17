#include <filesystem>
#include <fstream>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "tjy_forklift_mission/mission_snapshot_store.hpp"

namespace mission = tjy_forklift_mission;

namespace
{

class TemporaryDirectory final
{
public:
  TemporaryDirectory()
  {
    std::string pattern = "/tmp/tjy-mission-store-XXXXXX";
    storage_.assign(pattern.begin(), pattern.end());
    storage_.push_back('\0');
    const char * created = ::mkdtemp(storage_.data());
    if (created == nullptr) {
      throw std::runtime_error("mkdtemp failed");
    }
    path_ = created;
  }

  ~TemporaryDirectory()
  {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }

  const std::filesystem::path & path() const {return path_;}

private:
  std::vector<char> storage_;
  std::filesystem::path path_;
};

mission::MissionSnapshot snapshot()
{
  return {
    {{4U, mission::MissionOperation::kNavigate},
      {1U, mission::MissionOperation::kPrecisionDock},
      {1U, mission::MissionOperation::kPickup}},
    1U, 2U, 7U, 11U, mission::MissionState::kOperationalHold,
    mission::RecoveryBoundary::kReversible, mission::MissionLoadState::kEmpty};
}

}  // namespace

TEST(MissionSnapshotStore, AtomicallyRoundTripsCompleteSnapshot)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  const auto saved = store.save(snapshot());
  ASSERT_EQ(saved.status, mission::SnapshotSaveStatus::kCommitted) << saved.detail;
  const auto loaded = store.load();
  ASSERT_EQ(loaded.status, mission::SnapshotLoadStatus::kLoaded) << loaded.detail;
  ASSERT_TRUE(loaded.snapshot.has_value());
  EXPECT_EQ(loaded.snapshot->plan, snapshot().plan);
  EXPECT_EQ(loaded.snapshot->current_step, 1U);
  EXPECT_EQ(loaded.snapshot->action_progress, 2U);
  EXPECT_EQ(loaded.snapshot->task_epoch, 7U);
  EXPECT_EQ(loaded.snapshot->revision, 11U);
  EXPECT_EQ(loaded.snapshot->state, mission::MissionState::kOperationalHold);
  EXPECT_EQ(loaded.snapshot->load_state, mission::MissionLoadState::kEmpty);
}

TEST(MissionSnapshotStore, RetainsOnlyPreContactDropoffRetryHeading)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  mission::MissionSnapshot saved;
  saved.plan = {{1U, mission::MissionOperation::kPickup},
    {2U, mission::MissionOperation::kDropoff}, {4U, mission::MissionOperation::kNavigate}};
  saved.current_step = 1U;
  saved.task_epoch = 21U;
  saved.revision = 68U;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.action_progress = 1U;
  saved.dropoff_alignment_retry = true;
  ASSERT_EQ(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
  const auto loaded = store.load();
  ASSERT_TRUE(loaded.snapshot.has_value());
  EXPECT_TRUE(loaded.snapshot->dropoff_alignment_retry);
  saved.action_progress = 4U;
  EXPECT_NE(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
  saved.action_progress = 1U;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  EXPECT_NE(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
  saved.recovery_boundary = mission::RecoveryBoundary::kReversible;
  saved.current_step = 0U;
  saved.load_state = mission::MissionLoadState::kEmpty;
  EXPECT_NE(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
}

TEST(MissionSnapshotStore, RetainedLoadedGeometryRoundTripsAndLegacyDropoffActionsMigrate)
{
  TemporaryDirectory directory;
  const auto path = directory.path() / "mission.yaml";
  const mission::MissionSnapshotStore store(path);
  mission::MissionSnapshot saved;
  saved.plan = {{1U, mission::MissionOperation::kPickup},
    {2U, mission::MissionOperation::kDropoff}, {4U, mission::MissionOperation::kNavigate}};
  saved.current_step = 1U;
  saved.task_epoch = 21U;
  saved.revision = 68U;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.carried_pallet_geometry = mission::CarriedPalletGeometry{10U, 0.325, -0.018, -0.003};
  ASSERT_EQ(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
  auto loaded = store.load();
  ASSERT_TRUE(loaded.snapshot.has_value());
  ASSERT_TRUE(loaded.snapshot->carried_pallet_geometry.has_value());
  EXPECT_EQ(loaded.snapshot->carried_pallet_geometry->insertion_action_token, 10U);
  EXPECT_DOUBLE_EQ(loaded.snapshot->carried_pallet_geometry->face_x_m, 0.325);
  EXPECT_DOUBLE_EQ(loaded.snapshot->carried_pallet_geometry->face_y_m, -0.018);
  saved.load_state = mission::MissionLoadState::kEmpty;
  EXPECT_NE(store.save(saved).status, mission::SnapshotSaveStatus::kCommitted);
  for (unsigned progress = 0U; progress < 6U; ++progress) {
    std::ofstream(path) << "format_version: 3\ncurrent_step: 1\naction_progress: " << progress <<
      "\ntask_epoch: 21\nrevision: 68\nstate: awaiting_completion\n"
      "recovery_boundary: reversible\nload_state: loaded\nplan:\n"
      "- {station_id: 1, operation: pickup}\n"
      "- {station_id: 2, operation: dropoff}\n"
      "- {station_id: 4, operation: navigation}\n";
    loaded = store.load();
    ASSERT_TRUE(loaded.snapshot.has_value()) << loaded.detail;
    EXPECT_EQ(loaded.snapshot->action_progress, progress == 0U ? 0U : progress + 1U);
    EXPECT_FALSE(loaded.snapshot->carried_pallet_geometry.has_value());
  }
}

TEST(MissionSnapshotStore, FirstInitializationNeverOverwritesExistingSnapshot)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  auto existing = snapshot();
  existing.task_epoch = 41U;
  ASSERT_EQ(store.save_if_absent(existing).status, mission::SnapshotSaveStatus::kCommitted);

  auto replacement = existing;
  replacement.task_epoch = 42U;
  const auto rejected = store.save_if_absent(replacement);
  EXPECT_EQ(rejected.status, mission::SnapshotSaveStatus::kFailedBeforeCommit);

  const auto loaded = store.load();
  ASSERT_TRUE(loaded.snapshot.has_value());
  EXPECT_EQ(loaded.snapshot->task_epoch, 41U);
}

TEST(MissionSnapshotStore, MissingOrCorruptSnapshotNeverBecomesTaskState)
{
  TemporaryDirectory directory;
  const auto path = directory.path() / "mission.yaml";
  const mission::MissionSnapshotStore store(path);
  EXPECT_EQ(store.load().status, mission::SnapshotLoadStatus::kNotFound);

  std::ofstream(path) << "format_version: 1\ncurrent_step: wrong\n";
  const auto invalid = store.load();
  EXPECT_EQ(invalid.status, mission::SnapshotLoadStatus::kInvalid);
  EXPECT_FALSE(invalid.snapshot.has_value());
}

TEST(MissionSnapshotStore, RejectsUnsafeShapeBeforeReplacingLastGoodSnapshot)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  ASSERT_EQ(store.save(snapshot()).status, mission::SnapshotSaveStatus::kCommitted);

  auto unsafe = snapshot();
  unsafe.task_epoch = 0U;
  EXPECT_EQ(
    store.save(unsafe).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);

  unsafe = snapshot();
  unsafe.load_state = mission::MissionLoadState::kLoaded;
  EXPECT_EQ(
    store.save(unsafe).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);
  EXPECT_EQ(store.load().status, mission::SnapshotLoadStatus::kLoaded);
}

TEST(MissionSnapshotStore, UnsafeRestoredBoundaryStillDefersToMissionManualHold)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  auto unsafe = snapshot();
  unsafe.recovery_boundary = mission::RecoveryBoundary::kForkInserted;
  ASSERT_EQ(store.save(unsafe).status, mission::SnapshotSaveStatus::kCommitted);
  const auto loaded = store.load();
  ASSERT_TRUE(loaded.snapshot.has_value());

  mission::MissionCycle cycle(unsafe.plan);
  EXPECT_TRUE(cycle.restore(*loaded.snapshot));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kManualReviewHold);
  EXPECT_FALSE(cycle.decision().automatic_replay_allowed);
}

TEST(MissionSnapshotStore, RoundTripsInsertionInProgressBoundary)
{
  TemporaryDirectory directory;
  const mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  auto in_progress = snapshot();
  in_progress.current_step = 2U;
  in_progress.recovery_boundary = mission::RecoveryBoundary::kInsertionInProgress;
  in_progress.load_state = mission::MissionLoadState::kLoaded;

  ASSERT_EQ(store.save(in_progress).status, mission::SnapshotSaveStatus::kCommitted);
  const auto loaded = store.load();
  ASSERT_TRUE(loaded.snapshot.has_value());
  EXPECT_EQ(
    loaded.snapshot->recovery_boundary,
    mission::RecoveryBoundary::kInsertionInProgress);
  EXPECT_EQ(loaded.snapshot->load_state, mission::MissionLoadState::kLoaded);
}

TEST(MissionSnapshotStore, WriteSessionExcludesConcurrentStartupAndMaintenance)
{
  TemporaryDirectory directory;
  const auto path = directory.path() / "mission.yaml";
  {
    mission::MissionSnapshotWriteLock runtime(path);
    EXPECT_THROW(mission::MissionSnapshotWriteLock{path}, std::runtime_error);
    // 不同路径拼写仍锁同一个目录inode，读者不受阻。
    EXPECT_THROW(mission::MissionSnapshotWriteLock{directory.path() / "." / "mission.yaml"},
      std::runtime_error);
    mission::MissionSnapshotStore store(path);
    ASSERT_EQ(store.save(snapshot()).status, mission::SnapshotSaveStatus::kCommitted);
    EXPECT_TRUE(store.load().snapshot.has_value());
  }
  EXPECT_NO_THROW(mission::MissionSnapshotWriteLock{path});
}

TEST(MissionSnapshotStore, ManualResetBacksUpBeforeCommitAndRejectsReplayOrChangedBaseline)
{
  TemporaryDirectory directory;
  mission::MissionSnapshotStore store(directory.path() / "mission.yaml");
  mission::MissionSnapshotWriteLock lock(store.path());
  auto before = snapshot();
  before.current_step = 2U;
  before.action_progress = 5U;
  before.state = mission::MissionState::kManualReviewHold;
  before.recovery_boundary = mission::RecoveryBoundary::kInsertionInProgress;
  before.load_state = mission::MissionLoadState::kLoaded;
  ASSERT_EQ(store.save(before).status, mission::SnapshotSaveStatus::kCommitted);
  mission::MissionCycle cycle(before.plan);
  ASSERT_TRUE(cycle.restore(before));
  ASSERT_TRUE(cycle.confirm_manual_pickup_reset(true, true, true));
  const auto after = cycle.snapshot();
  auto wrong = before;
  ++wrong.revision;
  EXPECT_EQ(store.save_manual_reset(wrong, after).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);
  EXPECT_EQ(store.load().snapshot->revision, before.revision);
  auto invalid = after;
  invalid.current_step = 100U;
  EXPECT_EQ(store.save_manual_reset(before, invalid).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);
  EXPECT_FALSE(std::filesystem::exists(store.manual_reset_backup_path(before)));
  ASSERT_EQ(store.save_manual_reset(before, after).status, mission::SnapshotSaveStatus::kCommitted);
  const auto backup = mission::MissionSnapshotStore(store.manual_reset_backup_path(before)).load();
  ASSERT_TRUE(backup.snapshot.has_value());
  EXPECT_EQ(backup.snapshot->load_state, mission::MissionLoadState::kLoaded);
  EXPECT_EQ(backup.snapshot->action_progress, 5U);
  EXPECT_EQ(backup.snapshot->task_epoch, before.task_epoch);
  EXPECT_EQ(store.load().snapshot->load_state, mission::MissionLoadState::kEmpty);
  EXPECT_EQ(store.load().snapshot->action_progress, 0U);
  EXPECT_EQ(store.save_manual_reset(before, after).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);
  // 备份路径冲突/不可创建时，原任务必须保持原样。
  ASSERT_EQ(store.save(before).status, mission::SnapshotSaveStatus::kCommitted);
  EXPECT_EQ(store.save_manual_reset(before, after).status,
    mission::SnapshotSaveStatus::kFailedBeforeCommit);
  EXPECT_EQ(store.load().snapshot->revision, before.revision);
}
