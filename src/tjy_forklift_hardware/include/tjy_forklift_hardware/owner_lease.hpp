#ifndef TJY_FORKLIFT_HARDWARE__OWNER_LEASE_HPP_
#define TJY_FORKLIFT_HARDWARE__OWNER_LEASE_HPP_

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace tjy_forklift_hardware
{

// This move-only lease is a prerequisite for the future object that owns both
// CAN transports. It performs host lock coordination only and never opens CAN.
class DualCanOwnerLease final
{
public:
  static std::optional<DualCanOwnerLease> try_acquire(
    const std::filesystem::path & lock_directory,
    const std::string & steering_interface,
    const std::string & drive_lift_interface,
    std::string * error = nullptr) noexcept;

  ~DualCanOwnerLease();

  DualCanOwnerLease(DualCanOwnerLease && other) noexcept;
  DualCanOwnerLease & operator=(DualCanOwnerLease && other) noexcept;

  DualCanOwnerLease(const DualCanOwnerLease &) = delete;
  DualCanOwnerLease & operator=(const DualCanOwnerLease &) = delete;

  bool owns_pair() const noexcept;

private:
  explicit DualCanOwnerLease(std::vector<int> descriptors) noexcept;
  void release() noexcept;

  std::vector<int> descriptors_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__OWNER_LEASE_HPP_
