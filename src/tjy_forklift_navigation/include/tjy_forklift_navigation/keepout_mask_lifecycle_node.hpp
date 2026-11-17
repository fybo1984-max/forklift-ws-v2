#ifndef TJY_FORKLIFT_NAVIGATION__KEEPOUT_MASK_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_NAVIGATION__KEEPOUT_MASK_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/mission_keepout_state.hpp"
#include "tjy_forklift_interfaces/msg/navigation_keepout_status.hpp"
#include "tjy_forklift_navigation/keepout_mask_core.hpp"

namespace tjy_forklift_navigation
{

enum KeepoutRuntimeIssue : std::uint32_t
{
  kKeepoutRuntimeNone = 0U,
  kKeepoutRuntimeInactive = 1U << 0U,
  kKeepoutRuntimeMapMissing = 1U << 1U,
  kKeepoutRuntimeStateMissing = 1U << 2U,
  kKeepoutRuntimeStateStale = 1U << 3U,
  kKeepoutRuntimeInvalidInput = 1U << 4U,
  kKeepoutRuntimeFault = 1U << 5U,
  kKeepoutRuntimeCostmapMissing = 1U << 6U,
  kKeepoutRuntimeCostmapStale = 1U << 7U,
  kKeepoutRuntimeMaskUnapplied = 1U << 8U,
};

struct KeepoutMaskNodeConfig
{
  bool enabled{};
  std::string map_frame;
  std::string map_topic;
  std::string state_topic;
  std::string mask_topic;
  std::string status_topic;
  std::string global_costmap_topic;
  std::chrono::nanoseconds state_timeout{};
  std::chrono::nanoseconds global_costmap_timeout{};
  std::chrono::nanoseconds heartbeat_period{};
  std::vector<KeepoutPoint> station_1_polygon;
  std::vector<KeepoutPoint> station_2_polygon;
  std::vector<KeepoutPoint> station_3_polygon;
};

KeepoutMaskNodeConfig make_keepout_mask_node_config(
  const tjy_forklift_config::MissionConfiguration & mission);

class KeepoutMaskLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit KeepoutMaskLifecycleNode(
    tjy_forklift_config::MissionConfiguration mission,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

private:
  using Clock = std::chrono::steady_clock;
  struct AppliedContent
  {
    std::uint64_t task_epoch{};
    bool station_2_occupied{};
    bool station_3_occupied{};
  };
  void map_callback(const nav_msgs::msg::OccupancyGrid & message) noexcept;
  void state_callback(
    const tjy_forklift_interfaces::msg::MissionKeepoutState & message) noexcept;
  void global_costmap_callback(const nav2_msgs::msg::Costmap & message) noexcept;
  void heartbeat_callback() noexcept;
  void evaluate_locked(Clock::time_point now) noexcept;
  void publish_status_locked(Clock::time_point now, std::uint32_t issues) noexcept;
  void reset_locked() noexcept;

  const KeepoutMaskNodeConfig config_;
  std::mutex mutex_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr mask_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::NavigationKeepoutStatus>::SharedPtr
    status_publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::MissionKeepoutState>::SharedPtr
    state_subscription_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr
    global_costmap_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<nav_msgs::msg::MapMetaData> map_metadata_;
  std::optional<tjy_forklift_interfaces::msg::MissionKeepoutState> state_;
  std::optional<tjy_forklift_interfaces::msg::MissionKeepoutState> published_state_;
  std::optional<Clock::time_point> state_received_at_;
  std::optional<nav2_msgs::msg::Costmap> global_costmap_;
  std::optional<Clock::time_point> global_costmap_received_at_;
  // Humble的Costmap发布器在本机把metadata.update_time留为零；有效的
  // 发布时刻位于header.stamp。这里保存经过校验的内容证据时刻，而不是
  // 假定某一个上游字段永远存在。
  std::optional<builtin_interfaces::msg::Time> global_costmap_evidence_time_;
  std::optional<Clock::time_point> last_time_;
  std::optional<nav_msgs::msg::OccupancyGrid> last_valid_mask_;
  std::optional<nav_msgs::msg::OccupancyGrid> reviewed_zones_mask_;
  std::optional<builtin_interfaces::msg::Time> mask_published_at_;
  std::optional<AppliedContent> applied_content_;
  std::uint64_t mask_revision_{};
  bool configured_{};
  bool active_{};
  bool mask_applied_{};
  // Pure content cache only; heartbeat freshness and post-publication evidence
  // checks remain live. Invalidate on either mask or accepted costmap change.
  std::optional<bool> costmap_matches_;
  bool fault_latched_{};
};

}  // namespace tjy_forklift_navigation

#endif
