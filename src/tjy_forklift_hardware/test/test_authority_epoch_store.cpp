#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>

#include "tjy_forklift_hardware/authority_epoch_store.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

class TemporaryDirectory final
{
public:
  TemporaryDirectory()
  {
    std::string pattern = "/tmp/forklift_authority_epoch.XXXXXX";
    path_buffer_.assign(pattern.begin(), pattern.end());
    path_buffer_.push_back('\0');
    const auto * created = ::mkdtemp(path_buffer_.data());
    if (created == nullptr) {
      throw std::runtime_error("mkdtemp failed");
    }
    path_ = created;
  }

  ~TemporaryDirectory()
  {
    static_cast<void>(::chmod(path_.c_str(), S_IRWXU));
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }

  std::string file(const char * name = "authority_epoch.state") const
  {
    return (std::filesystem::path(path_) / name).string();
  }

  const std::string & path() const noexcept {return path_;}

private:
  std::vector<char> path_buffer_;
  std::string path_;
};

void write_fixture(const std::string & path, const std::string & bytes)
{
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(output.good());
  output << bytes;
  output.close();
  ASSERT_EQ(::chmod(path.c_str(), S_IRUSR | S_IWUSR), 0);
}

}  // namespace

TEST(AuthorityEpochStore, InitializesAdvancesAndRestoresStrictHighWatermark)
{
  TemporaryDirectory directory;
  const auto path = directory.file();

  auto missing = hw::try_open_atomic_authority_epoch_store(path);
  EXPECT_FALSE(missing.ready());
  EXPECT_EQ(missing.failure, hw::AuthorityEpochStoreOpenFailure::kMissingState);

  auto opened = hw::try_initialize_atomic_authority_epoch_store(path);
  ASSERT_TRUE(opened.ready()) << opened.detail;
  EXPECT_EQ(opened.persistence->high_watermark(), 1U);
  EXPECT_TRUE(opened.persistence->advance_to(41U));
  EXPECT_EQ(opened.persistence->high_watermark(), 41U);
  EXPECT_TRUE(opened.persistence->advance_to(41U));
  EXPECT_FALSE(opened.persistence->advance_to(40U));
  EXPECT_FALSE(opened.persistence->fault_latched());
  opened.persistence.reset();

  auto restored = hw::try_open_atomic_authority_epoch_store(path);
  ASSERT_TRUE(restored.ready()) << restored.detail;
  EXPECT_EQ(restored.persistence->high_watermark(), 41U);
  EXPECT_EQ(std::distance(
      std::filesystem::directory_iterator(directory.path()),
      std::filesystem::directory_iterator()), 1);

  auto duplicate = hw::try_initialize_atomic_authority_epoch_store(path);
  EXPECT_FALSE(duplicate.ready());
  EXPECT_EQ(
    duplicate.failure,
    hw::AuthorityEpochStoreOpenFailure::kAlreadyInitialized);
}

TEST(AuthorityEpochStore, RejectsMalformedPermissiveAndSymlinkState)
{
  TemporaryDirectory directory;
  const auto malformed_path = directory.file("malformed.state");
  write_fixture(malformed_path, "41\n");
  auto malformed = hw::try_open_atomic_authority_epoch_store(malformed_path);
  EXPECT_FALSE(malformed.ready());
  EXPECT_EQ(malformed.failure, hw::AuthorityEpochStoreOpenFailure::kMalformedState);

  const auto permissive_path = directory.file("permissive.state");
  write_fixture(permissive_path, "TJFORKLIFT_AUTHORITY_EPOCH_V1\n5\n");
  ASSERT_EQ(::chmod(permissive_path.c_str(), 0644), 0);
  auto permissive = hw::try_open_atomic_authority_epoch_store(permissive_path);
  EXPECT_FALSE(permissive.ready());
  EXPECT_EQ(permissive.failure, hw::AuthorityEpochStoreOpenFailure::kMalformedState);

  const auto target_path = directory.file("target.state");
  write_fixture(target_path, "TJFORKLIFT_AUTHORITY_EPOCH_V1\n9\n");
  const auto link_path = directory.file("link.state");
  ASSERT_EQ(::symlink(target_path.c_str(), link_path.c_str()), 0);
  auto symlink = hw::try_open_atomic_authority_epoch_store(link_path);
  EXPECT_FALSE(symlink.ready());
  EXPECT_EQ(symlink.failure, hw::AuthorityEpochStoreOpenFailure::kReadFailed);
}

TEST(AuthorityEpochStore, WriteFailureLatchesClosedWithoutAdvancingMemory)
{
  TemporaryDirectory directory;
  auto opened = hw::try_initialize_atomic_authority_epoch_store(directory.file());
  ASSERT_TRUE(opened.ready()) << opened.detail;
  ASSERT_EQ(::chmod(directory.path().c_str(), S_IRUSR | S_IXUSR), 0);

  EXPECT_FALSE(opened.persistence->advance_to(2U));
  EXPECT_TRUE(opened.persistence->fault_latched());
  EXPECT_FALSE(opened.persistence->ready());
  EXPECT_EQ(opened.persistence->high_watermark(), 1U);
  EXPECT_FALSE(opened.persistence->advance_to(3U));
}

TEST(AuthorityEpochStore, RejectsRelativePathAndMissingParent)
{
  auto relative = hw::try_open_atomic_authority_epoch_store("runtime/epoch.state");
  EXPECT_FALSE(relative.ready());
  EXPECT_EQ(relative.failure, hw::AuthorityEpochStoreOpenFailure::kInvalidPath);

  TemporaryDirectory directory;
  auto missing_parent = hw::try_initialize_atomic_authority_epoch_store(
    directory.file("missing/epoch.state"));
  EXPECT_FALSE(missing_parent.ready());
  EXPECT_EQ(
    missing_parent.failure,
    hw::AuthorityEpochStoreOpenFailure::kInitializeFailed);
}

TEST(AuthorityEpochStore, RuntimeDeletionOrValidOlderReplacementLatchesClosed)
{
  TemporaryDirectory directory;
  const auto path = directory.file();
  auto opened = hw::try_initialize_atomic_authority_epoch_store(path);
  ASSERT_TRUE(opened.ready()) << opened.detail;
  ASSERT_TRUE(opened.persistence->advance_to(41U));

  ASSERT_EQ(::unlink(path.c_str()), 0);
  EXPECT_FALSE(opened.persistence->advance_to(42U));
  EXPECT_TRUE(opened.persistence->fault_latched());
  EXPECT_EQ(opened.persistence->high_watermark(), 41U);

  const auto replacement_path = directory.file("replacement.state");
  auto replacement = hw::try_initialize_atomic_authority_epoch_store(replacement_path);
  ASSERT_TRUE(replacement.ready()) << replacement.detail;
  ASSERT_TRUE(replacement.persistence->advance_to(30U));
  replacement.persistence.reset();
  write_fixture(replacement_path, "TJFORKLIFT_AUTHORITY_EPOCH_V1\n20\n");
  replacement = hw::try_open_atomic_authority_epoch_store(replacement_path);
  ASSERT_TRUE(replacement.ready()) << replacement.detail;
  ASSERT_EQ(replacement.persistence->high_watermark(), 20U);
  write_fixture(replacement_path, "TJFORKLIFT_AUTHORITY_EPOCH_V1\n19\n");
  EXPECT_FALSE(replacement.persistence->advance_to(21U));
  EXPECT_TRUE(replacement.persistence->fault_latched());
}
