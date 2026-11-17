#ifndef TJY_FORKLIFT_HARDWARE__AUTHORITY_EPOCH_STORE_HPP_
#define TJY_FORKLIFT_HARDWARE__AUTHORITY_EPOCH_STORE_HPP_

#include <cstdint>
#include <memory>
#include <string>

namespace tjy_forklift_hardware
{

// Persistence boundary injected into the sole owner. Advancing the high-water
// mark is a prerequisite for accepting an authority epoch, never an audit done
// after motion has already been admitted.
class AuthorityEpochPersistence
{
public:
  virtual ~AuthorityEpochPersistence() = default;
  virtual bool ready() const noexcept = 0;
  virtual std::uint64_t high_watermark() const noexcept = 0;
  virtual bool advance_to(std::uint64_t epoch) noexcept = 0;
  virtual bool fault_latched() const noexcept = 0;
};

enum class AuthorityEpochStoreOpenFailure
{
  kNone,
  kInvalidPath,
  kMissingState,
  kAlreadyInitialized,
  kReadFailed,
  kMalformedState,
  kInitializeFailed,
};

struct AuthorityEpochStoreOpenResult
{
  std::unique_ptr<AuthorityEpochPersistence> persistence;
  AuthorityEpochStoreOpenFailure failure{AuthorityEpochStoreOpenFailure::kNone};
  std::string detail;

  bool ready() const noexcept
  {
    return persistence != nullptr && persistence->ready() &&
           failure == AuthorityEpochStoreOpenFailure::kNone;
  }
};

// Opens an existing versioned state file. Missing state is a hard failure: the
// live owner must never confuse deletion/rollback with a first installation.
// This function opens no ROS or CAN resource.
AuthorityEpochStoreOpenResult try_open_atomic_authority_epoch_store(
  const std::string & absolute_path) noexcept;

// One-shot provisioning boundary for an attended installation step. It fails
// if the final file already exists and publishes the fully-synced initial
// record atomically. Production owner startup never calls this function.
AuthorityEpochStoreOpenResult try_initialize_atomic_authority_epoch_store(
  const std::string & absolute_path) noexcept;

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__AUTHORITY_EPOCH_STORE_HPP_
