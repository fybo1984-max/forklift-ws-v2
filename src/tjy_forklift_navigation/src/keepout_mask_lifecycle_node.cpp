#include "tjy_forklift_navigation/keepout_mask_lifecycle_node.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_navigation
{
namespace
{
std::chrono::nanoseconds positive_duration(double seconds)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument("keepout timeout must be positive finite seconds");
  }
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
}

bool same_state(
  const tjy_forklift_interfaces::msg::MissionKeepoutState & left,
  const tjy_forklift_interfaces::msg::MissionKeepoutState & right) noexcept
{
  return left.task_epoch == right.task_epoch &&
         left.mission_revision == right.mission_revision &&
         left.station_1_pickup_reserved == right.station_1_pickup_reserved &&
         left.station_2_occupied == right.station_2_occupied &&
         left.station_3_occupied == right.station_3_occupied;
}

bool valid_stamp(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return stamp.sec >= 0 && stamp.nanosec < 1000000000U &&
         (stamp.sec != 0 || stamp.nanosec != 0U);
}

int compare_stamp(
  const builtin_interfaces::msg::Time & left,
  const builtin_interfaces::msg::Time & right) noexcept
{
  if (left.sec != right.sec) {return left.sec < right.sec ? -1 : 1;}
  if (left.nanosec != right.nanosec) {return left.nanosec < right.nanosec ? -1 : 1;}
  return 0;
}

bool same_costmap_snapshot(
  const nav2_msgs::msg::Costmap & left,
  const nav2_msgs::msg::Costmap & right) noexcept
{
  return left.header.frame_id == right.header.frame_id &&
         left.metadata == right.metadata && left.data == right.data;
}
}  // namespace

KeepoutMaskNodeConfig make_keepout_mask_node_config(
  const tjy_forklift_config::MissionConfiguration & mission)
{
  KeepoutMaskNodeConfig output;
  const auto & input = mission.navigation.keepout;
  output.enabled = input.enabled;
  output.map_frame = mission.frame_id;
  output.map_topic = mission.navigation.map_topic;
  output.state_topic = input.state_topic;
  output.mask_topic = input.mask_topic;
  output.status_topic = input.status_topic;
  output.global_costmap_topic = input.global_costmap_topic;
  output.state_timeout = positive_duration(input.state_timeout_s);
  output.global_costmap_timeout = positive_duration(input.global_costmap_timeout_s);
  output.heartbeat_period = output.state_timeout / 2;
  for (const auto & point : input.station_1_polygon) {
    output.station_1_polygon.push_back({point.x_m, point.y_m});
  }
  for (const auto & point : input.station_2_polygon) {
    output.station_2_polygon.push_back({point.x_m, point.y_m});
  }
  for (const auto & point : input.station_3_polygon) {
    output.station_3_polygon.push_back({point.x_m, point.y_m});
  }
  if (output.map_frame.empty() || output.map_topic.empty() || output.state_topic.empty() ||
    output.mask_topic.empty() || output.status_topic.empty() ||
    output.global_costmap_topic.empty() ||
    output.heartbeat_period <= std::chrono::nanoseconds::zero() ||
    (output.enabled &&
    (output.station_1_polygon.size() < 3U || output.station_2_polygon.size() < 3U ||
    output.station_3_polygon.size() < 3U)))
  {
    throw std::invalid_argument("invalid keepout runtime configuration");
  }
  return output;
}

KeepoutMaskLifecycleNode::KeepoutMaskLifecycleNode(
  tjy_forklift_config::MissionConfiguration mission, const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_keepout_mask", options),
  config_(make_keepout_mask_node_config(mission))
{
  if (!config_.enabled) {
    throw std::invalid_argument("keepout runtime is disabled");
  }
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {return CallbackReturn::FAILURE;}
  try {
    const auto durable_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    mask_publisher_ = rclcpp::create_publisher<nav_msgs::msg::OccupancyGrid>(
      *this, config_.mask_topic, durable_qos);
    status_publisher_ = rclcpp::create_publisher<
      tjy_forklift_interfaces::msg::NavigationKeepoutStatus>(
      *this, config_.status_topic, durable_qos);
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      config_.map_topic, durable_qos,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr message) {
        if (message) {map_callback(*message);}
      });
    state_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::MissionKeepoutState>(
      config_.state_topic, durable_qos,
      [this](const tjy_forklift_interfaces::msg::MissionKeepoutState::SharedPtr message) {
        if (message) {state_callback(*message);}
      });
    global_costmap_subscription_ = create_subscription<nav2_msgs::msg::Costmap>(
      config_.global_costmap_topic, durable_qos,
      [this](const nav2_msgs::msg::Costmap::SharedPtr message) {
        if (message) {global_costmap_callback(*message);}
      });
    timer_ = create_wall_timer(config_.heartbeat_period, [this]() {heartbeat_callback();});
    configured_ = true;
    active_ = false;
    publish_status_locked(Clock::now(), kKeepoutRuntimeInactive);
    return CallbackReturn::SUCCESS;
  } catch (...) {
    reset_locked();
    return CallbackReturn::ERROR;
  }
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || active_ || fault_latched_) {return CallbackReturn::FAILURE;}
  // 每次生命周期激活都重新发布mask，并等待激活后的全局costmap确认；
  // 不能沿用上一次Nav2进程的应用回执。
  published_state_.reset();
  applied_content_.reset();
  mask_applied_ = false;
  active_ = true;
  evaluate_locked(Clock::now());
  return CallbackReturn::SUCCESS;
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  publish_status_locked(Clock::now(), kKeepoutRuntimeInactive);
  return CallbackReturn::SUCCESS;
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  reset_locked();
  return CallbackReturn::SUCCESS;
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  publish_status_locked(Clock::now(), kKeepoutRuntimeInactive);
  return CallbackReturn::SUCCESS;
}

KeepoutMaskLifecycleNode::CallbackReturn KeepoutMaskLifecycleNode::on_error(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  fault_latched_ = true;
  publish_status_locked(Clock::now(), kKeepoutRuntimeFault);
  return CallbackReturn::SUCCESS;
}

void KeepoutMaskLifecycleNode::map_callback(
  const nav_msgs::msg::OccupancyGrid & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_) {return;}
  try {
    if (message.header.frame_id != config_.map_frame) {
      fault_latched_ = true;
    } else if (map_metadata_.has_value() &&
      (message.info.width != map_metadata_->width ||
      message.info.height != map_metadata_->height ||
      message.info.resolution != map_metadata_->resolution ||
      message.info.origin.position.x != map_metadata_->origin.position.x ||
      message.info.origin.position.y != map_metadata_->origin.position.y ||
      message.info.origin.orientation != map_metadata_->origin.orientation))
    {
      // 运行中地图几何变化不能静默重解释已审核的托盘多边形。
      fault_latched_ = true;
    } else {
      map_metadata_ = message.info;
    }
    evaluate_locked(Clock::now());
  } catch (...) {
    fault_latched_ = true;
    publish_status_locked(Clock::now(), kKeepoutRuntimeFault | kKeepoutRuntimeInvalidInput);
  }
}

void KeepoutMaskLifecycleNode::state_callback(
  const tjy_forklift_interfaces::msg::MissionKeepoutState & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_) {return;}
  const auto now = Clock::now();
  try {
    if (message.header.frame_id != config_.map_frame || message.task_epoch == 0U) {
      fault_latched_ = true;
    } else if (state_.has_value() &&
      (message.task_epoch < state_->task_epoch ||
      (message.task_epoch == state_->task_epoch &&
      message.mission_revision < state_->mission_revision) ||
      (message.task_epoch == state_->task_epoch &&
      message.mission_revision == state_->mission_revision && !same_state(message, *state_))))
    {
      fault_latched_ = true;
    } else {
      state_ = message;
      state_received_at_ = now;
    }
    evaluate_locked(now);
  } catch (...) {
    fault_latched_ = true;
    publish_status_locked(now, kKeepoutRuntimeFault | kKeepoutRuntimeInvalidInput);
  }
}

void KeepoutMaskLifecycleNode::global_costmap_callback(
  const nav2_msgs::msg::Costmap & message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_) {return;}
  const auto now = Clock::now();
  try {
    // Nav2 Humble的Costmap消息在当前安装版本中不填写metadata.update_time，
    // 但会填写header.stamp。若补丁版本提供update_time则优先使用；否则使用
    // 同一消息的header.stamp。后续仍逐格核对禁行区内容，时间戳不能单独放行。
    const auto evidence_time = valid_stamp(message.metadata.update_time) ?
      message.metadata.update_time : message.header.stamp;
    const builtin_interfaces::msg::Time ros_now = this->now();
    if (!valid_stamp(evidence_time) || compare_stamp(evidence_time, ros_now) > 0) {
      fault_latched_ = true;
      evaluate_locked(now);
      return;
    }
    if (global_costmap_evidence_time_.has_value()) {
      const int order = compare_stamp(evidence_time, *global_costmap_evidence_time_);
      if (order < 0) {
        // 延迟到达的旧raw costmap既不能确认新mask，也不能刷新新鲜度租约。
        evaluate_locked(now);
        return;
      }
      if (order == 0) {
        if (!global_costmap_.has_value() ||
          !same_costmap_snapshot(message, *global_costmap_))
        {
          fault_latched_ = true;
        }
        // 相同快照的重复发布不延长租约。
        evaluate_locked(now);
        return;
      }
    }
    global_costmap_ = message;
    costmap_matches_.reset();
    global_costmap_received_at_ = now;
    global_costmap_evidence_time_ = evidence_time;
    evaluate_locked(now);
  } catch (...) {
    fault_latched_ = true;
    publish_status_locked(now, kKeepoutRuntimeFault | kKeepoutRuntimeInvalidInput);
  }
}

void KeepoutMaskLifecycleNode::heartbeat_callback() noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {evaluate_locked(Clock::now());}
}

void KeepoutMaskLifecycleNode::evaluate_locked(Clock::time_point now) noexcept
{
  try {
    std::uint32_t issues = kKeepoutRuntimeNone;
    if (!active_) {issues |= kKeepoutRuntimeInactive;}
    if (!map_metadata_.has_value()) {issues |= kKeepoutRuntimeMapMissing;}
    if (!state_.has_value() || !state_received_at_.has_value()) {
      issues |= kKeepoutRuntimeStateMissing;
    } else if (now < *state_received_at_) {
      fault_latched_ = true;
    } else if (now - *state_received_at_ >= config_.state_timeout) {
      issues |= kKeepoutRuntimeStateStale;
    }
    if (!global_costmap_.has_value() || !global_costmap_received_at_.has_value()) {
      issues |= kKeepoutRuntimeCostmapMissing;
    } else if (now < *global_costmap_received_at_) {
      fault_latched_ = true;
    } else if (now - *global_costmap_received_at_ >= config_.global_costmap_timeout) {
      issues |= kKeepoutRuntimeCostmapStale;
    }
    if (last_time_.has_value() && now < *last_time_) {fault_latched_ = true;}
    last_time_ = now;
    if (fault_latched_) {issues |= kKeepoutRuntimeFault;}

    const std::uint32_t generation_blockers =
      kKeepoutRuntimeInactive | kKeepoutRuntimeMapMissing |
      kKeepoutRuntimeStateMissing | kKeepoutRuntimeStateStale |
      kKeepoutRuntimeFault;
    if ((issues & generation_blockers) == 0U) {
      const bool new_state = !published_state_.has_value() ||
        !same_state(*state_, *published_state_);
      if (new_state) {
        KeepoutMaskRequest request;
        request.map_frame = config_.map_frame;
        request.map_metadata = *map_metadata_;
        request.station_1_polygon_map = config_.station_1_polygon;
        request.station_1_pickup_reserved = state_->station_1_pickup_reserved;
        request.station_2_polygon_map = config_.station_2_polygon;
        request.station_3_polygon_map = config_.station_3_polygon;
        request.station_2_occupied = state_->station_2_occupied;
        request.station_3_occupied = state_->station_3_occupied;
        auto result = make_keepout_mask(request);
        request.station_1_pickup_reserved = true;
        request.station_2_occupied = true;
        request.station_3_occupied = true;
        auto reviewed = make_keepout_mask(request);
        if (!result.mask.has_value() || !reviewed.mask.has_value()) {
          issues |= kKeepoutRuntimeInvalidInput;
          fault_latched_ = true;
        } else if (mask_revision_ == std::numeric_limits<std::uint64_t>::max()) {
          fault_latched_ = true;
          issues |= kKeepoutRuntimeFault;
        } else {
          ++mask_revision_;
          const AppliedContent content{
            state_->task_epoch, state_->station_2_occupied,
            state_->station_3_occupied};
          const bool same_applied_content =
            applied_content_.has_value() &&
            applied_content_->task_epoch == content.task_epoch &&
            applied_content_->station_2_occupied == content.station_2_occupied &&
            applied_content_->station_3_occupied == content.station_3_occupied;
          result.mask->header.stamp = this->now();
          mask_published_at_ = result.mask->header.stamp;
          costmap_matches_.reset();
          last_valid_mask_ = std::move(*result.mask);
          reviewed_zones_mask_ = std::move(*reviewed.mask);
          mask_publisher_->publish(*last_valid_mask_);
          published_state_ = *state_;
          mask_applied_ = same_applied_content;
        }
      }

      if (!costmap_matches_.has_value()) {
        costmap_matches_ = last_valid_mask_.has_value() &&
          reviewed_zones_mask_.has_value() && global_costmap_.has_value() &&
          keepout_mask_applied_to_costmap(
          *last_valid_mask_, *reviewed_zones_mask_, *global_costmap_);
      }
      const bool costmap_matches = *costmap_matches_;
      // 每个新raw快照仍复核；重复任务心跳只复用内容计算，不延长地图租约。
      if (mask_applied_ && !costmap_matches) {mask_applied_ = false;}
      if (!mask_applied_ && costmap_matches && mask_published_at_.has_value() &&
        global_costmap_evidence_time_.has_value() &&
        compare_stamp(*global_costmap_evidence_time_, *mask_published_at_) > 0)
      {
        mask_applied_ = true;
        applied_content_ = AppliedContent{
          state_->task_epoch, state_->station_2_occupied,
          state_->station_3_occupied};
      }
      if (!mask_applied_) {
        issues |= kKeepoutRuntimeMaskUnapplied;
      }
    }
    if (fault_latched_) {issues |= kKeepoutRuntimeFault;}
    publish_status_locked(now, issues);
  } catch (...) {
    // 任何分配或ROS发布异常都撤销运动许可，但节点继续存活并保留上一张有效mask。
    fault_latched_ = true;
    publish_status_locked(now, kKeepoutRuntimeFault | kKeepoutRuntimeInvalidInput);
  }
}

void KeepoutMaskLifecycleNode::publish_status_locked(
  Clock::time_point, std::uint32_t issues) noexcept
{
  try {
    if (!status_publisher_) {return;}
    tjy_forklift_interfaces::msg::NavigationKeepoutStatus output;
    output.header.stamp = this->now();
    output.header.frame_id = config_.map_frame;
    if (state_.has_value()) {
      output.task_epoch = state_->task_epoch;
      output.mission_revision = state_->mission_revision;
    }
    output.mask_revision = mask_revision_;
    output.ready = issues == kKeepoutRuntimeNone && mask_revision_ != 0U;
    output.issue_mask = issues;
    status_publisher_->publish(output);
  } catch (...) {
    fault_latched_ = true;
  }
}

void KeepoutMaskLifecycleNode::reset_locked() noexcept
{
  try {
    if (timer_) {timer_->cancel();}
  } catch (...) {
    // 清理路径不得因ROS计时器异常让安全进程退出。
  }
  timer_.reset();
  global_costmap_subscription_.reset();
  state_subscription_.reset();
  map_subscription_.reset();
  status_publisher_.reset();
  mask_publisher_.reset();
  map_metadata_.reset();
  state_.reset();
  published_state_.reset();
  state_received_at_.reset();
  global_costmap_.reset();
  global_costmap_received_at_.reset();
  global_costmap_evidence_time_.reset();
  last_time_.reset();
  last_valid_mask_.reset();
  reviewed_zones_mask_.reset();
  mask_published_at_.reset();
  applied_content_.reset();
  costmap_matches_.reset();
  mask_revision_ = 0U;
  configured_ = false;
  active_ = false;
  mask_applied_ = false;
  fault_latched_ = false;
}

}  // namespace tjy_forklift_navigation
