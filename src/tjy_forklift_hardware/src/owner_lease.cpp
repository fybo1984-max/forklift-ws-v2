#include "tjy_forklift_hardware/owner_lease.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <exception>
#include <system_error>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

constexpr char kGlobalLockName[] = "tjy-forklift-dual-can-owner.lock";
constexpr char kCompatibilityPrefix[] = "forklift-can-writer-";

void assign_error(std::string * target, const std::string & message) noexcept
{
  if (target == nullptr) {
    return;
  }
  try {
    *target = message;
  } catch (...) {
    // Failure to allocate diagnostic text must not turn a denied lease into an
    // exception or an owner-ready state.
  }
}

bool is_safe_interface_name(const std::string & name)
{
  if (name.empty()) {
    return false;
  }
  return std::all_of(name.begin(), name.end(), [](unsigned char character) {
      return (character >= 'a' && character <= 'z') ||
             (character >= 'A' && character <= 'Z') ||
             (character >= '0' && character <= '9') ||
             character == '_' || character == '-' || character == '.';
    });
}

// 锁文件必须保持为稳定inode。若析构时先unlink再释放flock，第二个进程可在旧owner
// 尚未关闭CAN资源的窗口创建同名新inode并取得另一把锁，破坏唯一写入者约束。
void close_descriptors(std::vector<int> & descriptors) noexcept
{
  for (auto iterator = descriptors.rbegin(); iterator != descriptors.rend(); ++iterator) {
    static_cast<void>(::flock(*iterator, LOCK_UN));
    static_cast<void>(::close(*iterator));
  }
  descriptors.clear();
}

bool write_all(int descriptor, const std::string & text)
{
  std::size_t offset = 0U;
  while (offset < text.size()) {
    const auto count = ::write(
      descriptor, text.data() + offset, text.size() - offset);
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count <= 0) {
      return false;
    }
    offset += static_cast<std::size_t>(count);
  }
  return true;
}

bool acquire_file(
  const std::filesystem::path & path,
  const std::string & metadata,
  const std::string & label,
  std::vector<int> & descriptors,
  std::string & failure)
{
  // The lock directory (/run/lock) is a world-writable sticky directory, so
  // exclusion is enforced by flock alone, never by file permissions. A fixed
  // 0666 mode lets the root-side interface configurator and the unprivileged
  // owner open each other's lock files, and the explicit fchmod keeps the
  // sudo umask (typically 022) from silently producing 0640 files that the
  // other user can no longer open.
  const int descriptor = ::open(
    path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0666);
  if (descriptor < 0) {
    failure = label + " lock open failed: " + std::strerror(errno);
    if (errno == EACCES || errno == EPERM) {
      struct stat stale {};
      if (::stat(path.c_str(), &stale) == 0) {
        failure += " (lock file owned by uid " + std::to_string(stale.st_uid) +
          "; a lock left behind by another user blocks this one - remove it as that user or root)";
      }
    }
    return false;
  }

  struct stat attributes {};
  if (::fstat(descriptor, &attributes) != 0 || !S_ISREG(attributes.st_mode)) {
    failure = label + " lock is not a regular file";
    static_cast<void>(::close(descriptor));
    return false;
  }
  static_cast<void>(::fchmod(descriptor, 0666));
  if (::flock(descriptor, LOCK_EX | LOCK_NB) != 0) {
    failure = label + " lock is already held";
    static_cast<void>(::close(descriptor));
    return false;
  }
  // 核对路径仍指向已加锁的inode，避免外部替换导致两个进程锁住不同文件。
  struct stat on_disk {};
  if (::stat(path.c_str(), &on_disk) != 0 ||
    on_disk.st_dev != attributes.st_dev || on_disk.st_ino != attributes.st_ino)
  {
    failure = label + " lock file was replaced while acquiring";
    static_cast<void>(::flock(descriptor, LOCK_UN));
    static_cast<void>(::close(descriptor));
    return false;
  }

  descriptors.push_back(descriptor);
  if (::ftruncate(descriptor, 0) != 0 || ::lseek(descriptor, 0, SEEK_SET) < 0 ||
    !write_all(descriptor, metadata) || ::fsync(descriptor) != 0)
  {
    failure = label + " lock metadata write failed";
    return false;
  }
  return true;
}

}  // namespace

std::optional<DualCanOwnerLease> DualCanOwnerLease::try_acquire(
  const std::filesystem::path & lock_directory,
  const std::string & steering_interface,
  const std::string & drive_lift_interface,
  std::string * error) noexcept
{
  std::vector<int> descriptors;
  try {
    assign_error(error, "");
    if (!is_safe_interface_name(steering_interface) ||
      !is_safe_interface_name(drive_lift_interface))
    {
      assign_error(error, "interface names must use the admitted safe character set");
      return std::nullopt;
    }
    if (steering_interface == drive_lift_interface) {
      assign_error(error, "steering and drive/lift interfaces must be distinct");
      return std::nullopt;
    }

    std::error_code directory_error;
    if (!std::filesystem::is_directory(lock_directory, directory_error) || directory_error) {
      assign_error(error, "lock directory is missing or inaccessible");
      return std::nullopt;
    }

    const std::string metadata =
      "pid=" + std::to_string(::getpid()) +
      " steering=" + steering_interface +
      " drive_lift=" + drive_lift_interface + "\n";
    std::string failure;
    if (!acquire_file(
        lock_directory / kGlobalLockName, metadata, "global pair", descriptors,
        failure))
    {
      close_descriptors(descriptors);
      assign_error(error, failure);
      return std::nullopt;
    }

    std::array<std::string, 2> interfaces{steering_interface, drive_lift_interface};
    std::sort(interfaces.begin(), interfaces.end());
    for (const auto & interface_name : interfaces) {
      if (!acquire_file(
          lock_directory / (std::string(kCompatibilityPrefix) + interface_name + ".lock"),
          metadata, "interface " + interface_name, descriptors, failure))
      {
        close_descriptors(descriptors);
        assign_error(error, failure);
        return std::nullopt;
      }
    }

    DualCanOwnerLease lease(std::move(descriptors));
    return std::optional<DualCanOwnerLease>(std::move(lease));
  } catch (const std::exception & exception) {
    close_descriptors(descriptors);
    assign_error(error, std::string("owner lease failed closed: ") + exception.what());
  } catch (...) {
    close_descriptors(descriptors);
    assign_error(error, "owner lease failed closed: unknown error");
  }
  return std::nullopt;
}

DualCanOwnerLease::DualCanOwnerLease(std::vector<int> descriptors) noexcept
: descriptors_(std::move(descriptors))
{
}

DualCanOwnerLease::~DualCanOwnerLease()
{
  release();
}

DualCanOwnerLease::DualCanOwnerLease(DualCanOwnerLease && other) noexcept
: descriptors_(std::move(other.descriptors_))
{
  other.descriptors_.clear();
}

DualCanOwnerLease & DualCanOwnerLease::operator=(DualCanOwnerLease && other) noexcept
{
  if (this != &other) {
    release();
    descriptors_ = std::move(other.descriptors_);
    other.descriptors_.clear();
  }
  return *this;
}

bool DualCanOwnerLease::owns_pair() const noexcept
{
  return descriptors_.size() == 3U;
}

void DualCanOwnerLease::release() noexcept
{
  close_descriptors(descriptors_);
}

}  // namespace tjy_forklift_hardware
