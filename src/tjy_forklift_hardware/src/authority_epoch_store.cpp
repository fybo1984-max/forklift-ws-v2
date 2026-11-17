#include "tjy_forklift_hardware/authority_epoch_store.hpp"

#include <cerrno>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace tjy_forklift_hardware
{
namespace
{

constexpr std::string_view kFormatPrefix =
  "TJFORKLIFT_AUTHORITY_EPOCH_V1\n";
constexpr std::size_t kMaximumStateBytes = 96U;
constexpr std::uint64_t kInitialHighWatermark = 1U;

void assign_detail(std::string & destination, std::string_view source) noexcept
{
  try {
    destination.assign(source.data(), source.size());
  } catch (...) {
    destination.clear();
  }
}

AuthorityEpochStoreOpenResult failure(
  AuthorityEpochStoreOpenFailure reason, std::string_view detail) noexcept
{
  AuthorityEpochStoreOpenResult result;
  result.failure = reason;
  assign_detail(result.detail, detail);
  return result;
}

bool valid_path(const std::string & value) noexcept
{
  try {
    const std::filesystem::path path(value);
    return !value.empty() && path.is_absolute() && !path.filename().empty() &&
           path.lexically_normal() == path && path.parent_path().is_absolute();
  } catch (...) {
    return false;
  }
}

std::string serialized(std::uint64_t epoch)
{
  return std::string(kFormatPrefix) + std::to_string(epoch) + "\n";
}

bool write_all(int fd, const std::string & bytes) noexcept
{
  std::size_t offset = 0U;
  while (offset < bytes.size()) {
    const auto count = ::write(
      fd, bytes.data() + offset, bytes.size() - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    return false;
  }
  return true;
}

bool persist_atomically(
  const std::filesystem::path & path, std::uint64_t epoch) noexcept
{
  std::string temporary;
  try {
    temporary = path.string() + ".tmp.XXXXXX";
  } catch (...) {
    return false;
  }
  std::vector<char> name(temporary.begin(), temporary.end());
  name.push_back('\0');
  const int fd = ::mkstemp(name.data());
  if (fd < 0) {
    return false;
  }

  const std::string temp_path(name.data());
  bool renamed = false;
  const auto cleanup = [&]() noexcept {
      if (!renamed) {
        static_cast<void>(::unlink(temp_path.c_str()));
      }
    };

  const int descriptor_flags = ::fcntl(fd, F_GETFD);
  const std::string bytes = serialized(epoch);
  bool ok = descriptor_flags >= 0 &&
    ::fcntl(fd, F_SETFD, descriptor_flags | FD_CLOEXEC) == 0 &&
    ::fchmod(fd, S_IRUSR | S_IWUSR) == 0 && write_all(fd, bytes) &&
    ::fdatasync(fd) == 0;
  if (::close(fd) != 0) {
    ok = false;
  }
  if (!ok || ::rename(temp_path.c_str(), path.c_str()) != 0) {
    cleanup();
    return false;
  }
  renamed = true;

  const auto parent = path.parent_path().string();
  const int directory_fd = ::open(
    parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (directory_fd < 0) {
    return false;
  }
  ok = ::fsync(directory_fd) == 0;
  if (::close(directory_fd) != 0) {
    ok = false;
  }
  return ok;
}

bool initialize_atomically(
  const std::filesystem::path & path, std::uint64_t epoch) noexcept
{
  std::string temporary;
  try {
    temporary = path.string() + ".init.XXXXXX";
  } catch (...) {
    return false;
  }
  std::vector<char> name(temporary.begin(), temporary.end());
  name.push_back('\0');
  const int fd = ::mkstemp(name.data());
  if (fd < 0) {
    return false;
  }

  const std::string temp_path(name.data());
  const auto cleanup = [&]() noexcept {
      static_cast<void>(::unlink(temp_path.c_str()));
    };
  const int descriptor_flags = ::fcntl(fd, F_GETFD);
  const std::string bytes = serialized(epoch);
  bool ok = descriptor_flags >= 0 &&
    ::fcntl(fd, F_SETFD, descriptor_flags | FD_CLOEXEC) == 0 &&
    ::fchmod(fd, S_IRUSR | S_IWUSR) == 0 && write_all(fd, bytes) &&
    ::fdatasync(fd) == 0;
  if (::close(fd) != 0) {
    ok = false;
  }
  if (!ok) {
    cleanup();
    return false;
  }

  // link(2) publishes an already-synced inode without replacing an existing
  // state file. This is the initialization equivalent of rename-at-update,
  // while preserving the one-shot EEXIST safety boundary.
  if (::link(temp_path.c_str(), path.c_str()) != 0) {
    cleanup();
    return false;
  }
  cleanup();

  const auto parent = path.parent_path().string();
  const int directory_fd = ::open(
    parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (directory_fd < 0) {
    return false;
  }
  ok = ::fsync(directory_fd) == 0;
  if (::close(directory_fd) != 0) {
    ok = false;
  }
  return ok;
}

enum class ReadStateKind {kMissing, kValue, kFailure, kMalformed};

struct ReadState
{
  ReadStateKind kind{ReadStateKind::kFailure};
  std::uint64_t epoch{};
};

ReadState read_state(const std::filesystem::path & path) noexcept
{
  const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) {
    return {errno == ENOENT ? ReadStateKind::kMissing : ReadStateKind::kFailure, 0U};
  }

  struct stat metadata {};
  if (::fstat(fd, &metadata) != 0 || !S_ISREG(metadata.st_mode) ||
    metadata.st_size <= 0 ||
    metadata.st_size > static_cast<off_t>(kMaximumStateBytes) ||
    (metadata.st_mode & (S_IRWXG | S_IRWXO)) != 0)
  {
    static_cast<void>(::close(fd));
    return {ReadStateKind::kMalformed, 0U};
  }

  std::string bytes;
  try {
    bytes.resize(static_cast<std::size_t>(metadata.st_size));
  } catch (...) {
    static_cast<void>(::close(fd));
    return {ReadStateKind::kFailure, 0U};
  }
  std::size_t offset = 0U;
  while (offset < bytes.size()) {
    const auto count = ::read(fd, bytes.data() + offset, bytes.size() - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    static_cast<void>(::close(fd));
    return {ReadStateKind::kFailure, 0U};
  }
  char extra{};
  const auto extra_count = ::read(fd, &extra, 1U);
  const bool close_ok = ::close(fd) == 0;
  if (extra_count != 0 || !close_ok) {
    return {ReadStateKind::kFailure, 0U};
  }

  if (bytes.size() <= kFormatPrefix.size() + 1U ||
    bytes.compare(0U, kFormatPrefix.size(), kFormatPrefix) != 0 ||
    bytes.back() != '\n')
  {
    return {ReadStateKind::kMalformed, 0U};
  }
  const auto digits = std::string_view(bytes).substr(
    kFormatPrefix.size(), bytes.size() - kFormatPrefix.size() - 1U);
  std::uint64_t value{};
  const auto parsed = std::from_chars(
    digits.data(), digits.data() + digits.size(), value);
  if (parsed.ec != std::errc{} || parsed.ptr != digits.data() + digits.size() ||
    value == 0U)
  {
    return {ReadStateKind::kMalformed, 0U};
  }
  return {ReadStateKind::kValue, value};
}

class AtomicAuthorityEpochStore final : public AuthorityEpochPersistence
{
public:
  AtomicAuthorityEpochStore(std::filesystem::path path, std::uint64_t high_watermark)
  : path_(std::move(path)), high_watermark_(high_watermark) {}

  bool ready() const noexcept override
  {
    return !fault_latched_ && high_watermark_ != 0U;
  }

  std::uint64_t high_watermark() const noexcept override
  {
    return high_watermark_;
  }

  bool advance_to(std::uint64_t epoch) noexcept override
  {
    if (fault_latched_ || epoch == 0U || epoch < high_watermark_) {
      return false;
    }
    // Re-read before every acceptance, including an idempotent one. Deletion,
    // replacement, a valid-but-older rollback, or corruption while this owner
    // is alive must latch closed instead of being silently overwritten.
    const auto current = read_state(path_);
    if (current.kind != ReadStateKind::kValue ||
      current.epoch != high_watermark_)
    {
      fault_latched_ = true;
      return false;
    }
    if (epoch == high_watermark_) {
      return true;
    }
    if (!persist_atomically(path_, epoch)) {
      fault_latched_ = true;
      return false;
    }
    high_watermark_ = epoch;
    return true;
  }

  bool fault_latched() const noexcept override
  {
    return fault_latched_;
  }

private:
  const std::filesystem::path path_;
  std::uint64_t high_watermark_{};
  bool fault_latched_{false};
};

}  // namespace

AuthorityEpochStoreOpenResult try_open_atomic_authority_epoch_store(
  const std::string & absolute_path) noexcept
{
  if (!valid_path(absolute_path)) {
    return failure(
      AuthorityEpochStoreOpenFailure::kInvalidPath,
      "authority epoch state path must be a normalized absolute file path");
  }
  try {
    const std::filesystem::path path(absolute_path);
    const auto restored = read_state(path);
    if (restored.kind == ReadStateKind::kFailure) {
      return failure(
        AuthorityEpochStoreOpenFailure::kReadFailed,
        "authority epoch state could not be read safely");
    }
    if (restored.kind == ReadStateKind::kMalformed) {
      return failure(
        AuthorityEpochStoreOpenFailure::kMalformedState,
        "authority epoch state is malformed or has unsafe permissions");
    }
    if (restored.kind == ReadStateKind::kValue) {
      AuthorityEpochStoreOpenResult result;
      result.persistence = std::make_unique<AtomicAuthorityEpochStore>(
        path, restored.epoch);
      return result;
    }
    return failure(
      AuthorityEpochStoreOpenFailure::kMissingState,
      "authority epoch state is missing; attended provisioning is required");
  } catch (...) {
    return failure(
      AuthorityEpochStoreOpenFailure::kReadFailed,
      "authority epoch store allocation failed closed");
  }
}

AuthorityEpochStoreOpenResult try_initialize_atomic_authority_epoch_store(
  const std::string & absolute_path) noexcept
{
  if (!valid_path(absolute_path)) {
    return failure(
      AuthorityEpochStoreOpenFailure::kInvalidPath,
      "authority epoch state path must be a normalized absolute file path");
  }
  try {
    const std::filesystem::path path(absolute_path);
    const auto existing = read_state(path);
    if (existing.kind == ReadStateKind::kValue ||
      existing.kind == ReadStateKind::kMalformed)
    {
      return failure(
        AuthorityEpochStoreOpenFailure::kAlreadyInitialized,
        "authority epoch state already exists and will not be replaced");
    }
    if (existing.kind == ReadStateKind::kFailure) {
      return failure(
        AuthorityEpochStoreOpenFailure::kReadFailed,
        "authority epoch state could not be checked safely");
    }
    if (!initialize_atomically(path, kInitialHighWatermark)) {
      return failure(
        AuthorityEpochStoreOpenFailure::kInitializeFailed,
        "authority epoch state could not be initialized atomically");
    }
    return try_open_atomic_authority_epoch_store(absolute_path);
  } catch (...) {
    return failure(
      AuthorityEpochStoreOpenFailure::kInitializeFailed,
      "authority epoch initialization failed closed");
  }
}

}  // namespace tjy_forklift_hardware
