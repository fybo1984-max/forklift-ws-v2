#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/authority_epoch_store.hpp"
#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

class TemporaryDirectory final
{
public:
  TemporaryDirectory()
  {
    std::string pattern = "/tmp/forklift_owner_factory.XXXXXX";
    buffer_.assign(pattern.begin(), pattern.end());
    buffer_.push_back('\0');
    const auto * created = ::mkdtemp(buffer_.data());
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

  std::string state_path() const
  {
    return (std::filesystem::path(path_) / "authority_epoch.state").string();
  }

  std::string missing_parent_state_path() const
  {
    return (std::filesystem::path(path_) / "missing" / "authority_epoch.state").string();
  }

private:
  std::vector<char> buffer_;
  std::string path_;
};

struct ResourceLifetime
{
  std::size_t monitor_open_calls{};
  std::size_t transport_open_calls{};
  std::size_t monitor_destructors{};
  std::size_t transport_destructors{};
  std::size_t send_calls{};
};

class FakeMonitor final : public hw::OwnedCanLinkMonitor
{
public:
  FakeMonitor(std::shared_ptr<ResourceLifetime> lifetime, bool valid)
  : lifetime_(std::move(lifetime)), valid_(valid) {}

  ~FakeMonitor() override
  {
    ++lifetime_->monitor_destructors;
  }

  bool valid() const noexcept override
  {
    return valid_;
  }

  hw::CanLinkMonitorReceiveResult receive() noexcept override
  {
    hw::CanLinkMonitorReceiveResult result;
    result.kind = hw::CanLinkMonitorReceiveKind::kWouldBlock;
    return result;
  }

private:
  std::shared_ptr<ResourceLifetime> lifetime_;
  bool valid_{};
};

class FakeTransport final : public hw::OwnedCanTransport
{
public:
  FakeTransport(std::shared_ptr<ResourceLifetime> lifetime, bool owns_pair)
  : lifetime_(std::move(lifetime)), owns_pair_(owns_pair) {}

  ~FakeTransport() override
  {
    ++lifetime_->transport_destructors;
  }

  bool owns_pair() const noexcept override
  {
    return owns_pair_;
  }

  hw::TransportSendResult send(
    hw::CanBusRole, const hw::CanFrame &) noexcept override
  {
    ++lifetime_->send_calls;
    return {false, 0};
  }

  hw::TransportReceiveResult receive(hw::CanBusRole bus) noexcept override
  {
    hw::TransportReceiveResult result;
    result.kind = hw::TransportReceiveKind::kWouldBlock;
    result.bus = bus;
    return result;
  }

private:
  std::shared_ptr<ResourceLifetime> lifetime_;
  bool owns_pair_{};
};

class FakeResources final : public hw::CanOwnerRuntimeResourceProvider
{
public:
  std::unique_ptr<hw::OwnedCanLinkMonitor> open_link_monitor(
    const hw::DualCanTransportConfig &, std::string * error) noexcept override
  {
    ++lifetime->monitor_open_calls;
    if (fail_monitor) {
      if (error != nullptr) {
        *error = "injected monitor failure";
      }
      return nullptr;
    }
    return std::make_unique<FakeMonitor>(lifetime, monitor_valid);
  }

  std::unique_ptr<hw::OwnedCanTransport> open_transport(
    const hw::DualCanTransportConfig &, std::string * error) noexcept override
  {
    ++lifetime->transport_open_calls;
    if (fail_transport) {
      if (error != nullptr) {
        *error = "injected transport failure";
      }
      return nullptr;
    }
    if (after_transport_open) {
      try {
        after_transport_open();
      } catch (...) {
        if (error != nullptr) {
          *error = "injected post-lock state mutation failed";
        }
        return nullptr;
      }
    }
    return std::make_unique<FakeTransport>(lifetime, transport_owns_pair);
  }

  std::shared_ptr<ResourceLifetime> lifetime =
    std::make_shared<ResourceLifetime>();
  bool fail_monitor{false};
  bool monitor_valid{true};
  bool fail_transport{false};
  bool transport_owns_pair{true};
  std::function<void()> after_transport_open;
};

hw::HardwareRuntimeConfig runtime_config(const std::string & state_path)
{
  const auto vehicle =
    tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  auto output = hw::make_hardware_runtime_config(vehicle);
  output.authority_epoch_state_path = state_path;
  return output;
}

void provision_state(const std::string & path)
{
  auto initialized = hw::try_initialize_atomic_authority_epoch_store(path);
  ASSERT_TRUE(initialized.ready()) << initialized.detail;
}

}  // namespace

TEST(CanOwnerRuntimeFactory, AssemblesOneOwnedRuntimeFromYamlConfig)
{
  TemporaryDirectory directory;
  provision_state(directory.state_path());
  FakeResources resources;
  auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(directory.state_path()), resources);

  ASSERT_TRUE(result.ready());
  EXPECT_EQ(result.failure, hw::CanOwnerRuntimeOpenFailure::kNone);
  EXPECT_TRUE(result.detail.empty());
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->monitor_destructors, 0U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 0U);
  const auto restored = result.runtime->authority_state();
  EXPECT_EQ(restored.authority, hw::ControlAuthority::kNone);
  EXPECT_EQ(restored.epoch, 1U);
  EXPECT_FALSE(restored.persistence_fault_latched);

  result.runtime.reset();
  EXPECT_EQ(resources.lifetime->monitor_destructors, 1U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 1U);
}

TEST(CanOwnerRuntimeFactory, MonitorFailurePreventsTransportOpen)
{
  TemporaryDirectory directory;
  provision_state(directory.state_path());
  FakeResources resources;
  resources.fail_monitor = true;

  const auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(directory.state_path()), resources);
  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kLinkMonitorOpenFailed);
  EXPECT_EQ(result.detail, "injected monitor failure");
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 0U);
}

TEST(CanOwnerRuntimeFactory, TransportFailureReleasesTheReadOnlyMonitor)
{
  TemporaryDirectory directory;
  provision_state(directory.state_path());
  FakeResources resources;
  resources.fail_transport = true;

  const auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(directory.state_path()), resources);
  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kTransportOpenFailed);
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->monitor_destructors, 1U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 0U);
}

TEST(CanOwnerRuntimeFactory, InvalidResourceProofReleasesEveryPartialResource)
{
  TemporaryDirectory directory;
  provision_state(directory.state_path());
  FakeResources resources;
  resources.transport_owns_pair = false;

  const auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(directory.state_path()), resources);
  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kTransportOpenFailed);
  EXPECT_EQ(resources.lifetime->monitor_destructors, 1U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 1U);
}

TEST(CanOwnerRuntimeFactory, InvalidConfigCannotTouchAnyRuntimeResource)
{
  TemporaryDirectory directory;
  provision_state(directory.state_path());
  FakeResources resources;
  auto config = runtime_config(directory.state_path());
  config.transport.owner_lock_directory = "/tmp/split-owner-domain";

  const auto result = hw::try_assemble_can_owner_runtime(config, resources);
  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kInvalidConfiguration);
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 0U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 0U);
}

TEST(CanOwnerRuntimeFactory, MissingEpochStateRejectsBeforeRuntimeResources)
{
  TemporaryDirectory directory;
  FakeResources resources;
  const auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(directory.state_path()), resources);

  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kAuthorityEpochRestoreFailed);
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 0U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 0U);
  EXPECT_EQ(resources.lifetime->monitor_destructors, 0U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 0U);
  EXPECT_EQ(resources.lifetime->send_calls, 0U);
}

TEST(CanOwnerRuntimeFactory, PostLockOlderStateReleasesOwnerWithoutSending)
{
  TemporaryDirectory directory;
  const auto path = directory.state_path();
  provision_state(path);
  {
    auto state = hw::try_open_atomic_authority_epoch_store(path);
    ASSERT_TRUE(state.ready()) << state.detail;
    ASSERT_TRUE(state.persistence->advance_to(41U));
  }

  FakeResources resources;
  resources.after_transport_open = [path]() {
      std::ofstream output(path, std::ios::binary | std::ios::trunc);
      if (!output.good()) {
        throw std::runtime_error("state fixture open failed");
      }
      output << "TJFORKLIFT_AUTHORITY_EPOCH_V1\n20\n";
      output.close();
      if (::chmod(path.c_str(), S_IRUSR | S_IWUSR) != 0) {
        throw std::runtime_error("state fixture chmod failed");
      }
    };

  const auto result = hw::try_assemble_can_owner_runtime(
    runtime_config(path), resources);
  EXPECT_FALSE(result.ready());
  EXPECT_EQ(
    result.failure,
    hw::CanOwnerRuntimeOpenFailure::kAuthorityEpochRestoreFailed);
  EXPECT_EQ(resources.lifetime->monitor_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->transport_open_calls, 1U);
  EXPECT_EQ(resources.lifetime->monitor_destructors, 1U);
  EXPECT_EQ(resources.lifetime->transport_destructors, 1U);
  EXPECT_EQ(resources.lifetime->send_calls, 0U);
}
