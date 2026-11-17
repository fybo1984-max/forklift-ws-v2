#include <gtest/gtest.h>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "tjy_forklift_hardware/owner_lease.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

class TemporaryDirectory
{
public:
  TemporaryDirectory()
  {
    std::array<char, 64> pattern{};
    const std::string prefix = "/tmp/tjy-owner-lease-XXXXXX";
    std::copy(prefix.begin(), prefix.end(), pattern.begin());
    char * result = ::mkdtemp(pattern.data());
    if (result == nullptr) {
      throw std::runtime_error("failed to create test directory");
    }
    path_ = result;
  }

  ~TemporaryDirectory()
  {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }

  const std::filesystem::path & path() const {return path_;}

private:
  std::filesystem::path path_;
};

TEST(DualCanOwnerLease, HoldsThePairAndReleasesForTheNextOwner)
{
  TemporaryDirectory directory;
  std::string error;
  auto first = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  ASSERT_TRUE(first.has_value()) << error;
  EXPECT_TRUE(first->owns_pair());

  auto blocked = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  EXPECT_FALSE(blocked.has_value());
  EXPECT_FALSE(error.empty());

  first.reset();
  auto next = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  ASSERT_TRUE(next.has_value()) << error;
  EXPECT_TRUE(next->owns_pair());
}

TEST(DualCanOwnerLease, GlobalLockCannotBeBypassedWithDifferentNames)
{
  TemporaryDirectory directory;
  auto first = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  ASSERT_TRUE(first.has_value());

  std::string error;
  auto renamed = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_other_a", "can_other_b", &error);
  EXPECT_FALSE(renamed.has_value());
  EXPECT_NE(error.find("global"), std::string::npos);
}

TEST(DualCanOwnerLease, RejectsUnsafeOrDuplicateInterfaceNames)
{
  TemporaryDirectory directory;
  for (const auto & names : {
      std::pair<std::string, std::string>{"", "can_drive_lift"},
      {"can_steering", "can_steering"},
      {"../can_steering", "can_drive_lift"},
      {"can/steering", "can_drive_lift"},
      {"can steering", "can_drive_lift"}})
  {
    std::string error;
    auto lease = hw::DualCanOwnerLease::try_acquire(
      directory.path(), names.first, names.second, &error);
    EXPECT_FALSE(lease.has_value());
    EXPECT_FALSE(error.empty());
  }
}

TEST(DualCanOwnerLease, RefusesSymlinkLockFiles)
{
  TemporaryDirectory directory;
  const auto target = directory.path() / "target";
  std::ofstream(target) << "not a lock";
  const auto global = directory.path() / "tjy-forklift-dual-can-owner.lock";
  ASSERT_EQ(::symlink(target.c_str(), global.c_str()), 0);

  std::string error;
  auto lease = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  EXPECT_FALSE(lease.has_value());
  EXPECT_FALSE(error.empty());
}

TEST(DualCanOwnerLease, LegacyInterfaceLockBlocksTheWholePair)
{
  TemporaryDirectory directory;
  const auto legacy_path =
    directory.path() / "forklift-can-writer-can_drive_lift.lock";
  const int legacy = ::open(legacy_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0660);
  ASSERT_GE(legacy, 0);
  ASSERT_EQ(::flock(legacy, LOCK_EX | LOCK_NB), 0);

  std::string error;
  auto blocked = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  EXPECT_FALSE(blocked.has_value());
  EXPECT_NE(error.find("can_drive_lift"), std::string::npos);

  ASSERT_EQ(::flock(legacy, LOCK_UN), 0);
  ASSERT_EQ(::close(legacy), 0);
  auto accepted = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  ASSERT_TRUE(accepted.has_value()) << error;
}

TEST(DualCanOwnerLease, MoveTransfersOwnership)
{
  TemporaryDirectory directory;
  auto original = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  ASSERT_TRUE(original.has_value());

  hw::DualCanOwnerLease moved(std::move(*original));
  EXPECT_FALSE(original->owns_pair());
  EXPECT_TRUE(moved.owns_pair());
}

TEST(DualCanOwnerLease, ChildProcessCannotAcquireAParentHeldPair)
{
  TemporaryDirectory directory;
  int start_pipe[2]{};
  int result_pipe[2]{};
  ASSERT_EQ(::pipe(start_pipe), 0);
  ASSERT_EQ(::pipe(result_pipe), 0);

  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(start_pipe[1]);
    ::close(result_pipe[0]);
    char start{};
    if (::read(start_pipe[0], &start, 1) != 1) {
      _exit(2);
    }
    const auto contender = hw::DualCanOwnerLease::try_acquire(
      directory.path(), "can_steering", "can_drive_lift");
    const char result = contender.has_value() ? '1' : '0';
    const bool wrote = ::write(result_pipe[1], &result, 1) == 1;
    _exit(wrote ? 0 : 3);
  }

  ::close(start_pipe[0]);
  ::close(result_pipe[1]);
  auto parent = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  ASSERT_TRUE(parent.has_value());
  const char start = 'x';
  ASSERT_EQ(::write(start_pipe[1], &start, 1), 1);
  char result{};
  ASSERT_EQ(::read(result_pipe[0], &result, 1), 1);
  EXPECT_EQ(result, '0');

  int status{};
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  ::close(start_pipe[1]);
  ::close(result_pipe[0]);
}


TEST(DualCanOwnerLease, ReleaseKeepsStableLockFilesForTheNextOwner)
{
  TemporaryDirectory directory;
  auto lease = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  ASSERT_TRUE(lease.has_value());
  ASSERT_TRUE(lease->owns_pair());

  const auto global_path = directory.path() / "tjy-forklift-dual-can-owner.lock";
  const auto steering_path =
    directory.path() / "forklift-can-writer-can_steering.lock";
  const auto drive_lift_path =
    directory.path() / "forklift-can-writer-can_drive_lift.lock";
  ASSERT_TRUE(std::filesystem::exists(global_path));
  ASSERT_TRUE(std::filesystem::exists(steering_path));
  ASSERT_TRUE(std::filesystem::exists(drive_lift_path));

  lease.reset();
  // 文件保留、flock释放。稳定inode避免旧owner析构期间出现第二把同名锁。
  EXPECT_TRUE(std::filesystem::exists(global_path));
  EXPECT_TRUE(std::filesystem::exists(steering_path));
  EXPECT_TRUE(std::filesystem::exists(drive_lift_path));
  auto next = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  EXPECT_TRUE(next.has_value());
}

TEST(DualCanOwnerLease, StaleLockFileIsReclaimedAndNormalized)
{
  TemporaryDirectory directory;
  const auto global_path = directory.path() / "tjy-forklift-dual-can-owner.lock";
  const int stale = ::open(global_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0640);
  ASSERT_GE(stale, 0);
  ASSERT_EQ(::close(stale), 0);
  // sudo's umask 022 historically produced 0640 files the other user could no
  // longer open; the mode must be normalized on acquisition.
  ASSERT_EQ(::chmod(global_path.c_str(), 0640), 0);

  std::string error;
  auto lease = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  ASSERT_TRUE(lease.has_value()) << error;

  struct stat attributes {};
  ASSERT_EQ(::stat(global_path.c_str(), &attributes), 0);
  EXPECT_EQ(attributes.st_mode & 0777, 0666);

  lease.reset();
  EXPECT_TRUE(std::filesystem::exists(global_path));
}

TEST(DualCanOwnerLease, UmaskDoesNotLeakIntoLockFileMode)
{
  TemporaryDirectory directory;
  const mode_t previous = ::umask(077);
  auto lease = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift");
  const bool acquired = lease.has_value();
  ::umask(previous);
  ASSERT_TRUE(acquired);

  const auto global_path = directory.path() / "tjy-forklift-dual-can-owner.lock";
  struct stat attributes {};
  ASSERT_EQ(::stat(global_path.c_str(), &attributes), 0);
  EXPECT_EQ(attributes.st_mode & 0777, 0666);
}

TEST(DualCanOwnerLease, ForeignOwnedLockFileGivesActionableError)
{
  TemporaryDirectory directory;
  const auto global_path = directory.path() / "tjy-forklift-dual-can-owner.lock";
  const int blocked = ::open(global_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
  ASSERT_GE(blocked, 0);
  ASSERT_EQ(::close(blocked), 0);
  ASSERT_EQ(::chmod(global_path.c_str(), 0000), 0);

  std::string error;
  auto lease = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  EXPECT_FALSE(lease.has_value());
  EXPECT_NE(error.find("owned by uid"), std::string::npos) << error;
  EXPECT_NE(error.find("remove it as that user or root"), std::string::npos) << error;

  ASSERT_EQ(::chmod(global_path.c_str(), 0600), 0);
}

TEST(DualCanOwnerLease, FailedPairAcquisitionCleansUpPartialLocks)
{
  TemporaryDirectory directory;
  const auto global_path = directory.path() / "tjy-forklift-dual-can-owner.lock";
  const auto legacy_path =
    directory.path() / "forklift-can-writer-can_drive_lift.lock";
  const int legacy = ::open(legacy_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0660);
  ASSERT_GE(legacy, 0);
  ASSERT_EQ(::flock(legacy, LOCK_EX | LOCK_NB), 0);

  std::string error;
  auto blocked = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  EXPECT_FALSE(blocked.has_value());
  // 部分取得的flock必须释放，但稳定锁文件不删除。
  EXPECT_TRUE(std::filesystem::exists(global_path));
  EXPECT_TRUE(std::filesystem::exists(legacy_path));

  ASSERT_EQ(::flock(legacy, LOCK_UN), 0);
  ASSERT_EQ(::close(legacy), 0);
  auto accepted = hw::DualCanOwnerLease::try_acquire(
    directory.path(), "can_steering", "can_drive_lift", &error);
  ASSERT_TRUE(accepted.has_value()) << error;
}

}  // namespace
