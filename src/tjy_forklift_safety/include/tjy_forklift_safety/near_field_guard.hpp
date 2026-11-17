#ifndef TJY_FORKLIFT_SAFETY__NEAR_FIELD_GUARD_HPP_
#define TJY_FORKLIFT_SAFETY__NEAR_FIELD_GUARD_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace tjy_forklift_safety
{

struct Point2
{
  // Coordinates are metres in base_footprint: +x vehicle front, +y left.
  double x_m{};
  double y_m{};
};

enum class SensorIndex : std::size_t
{
  kFrontLeft = 0U,
  kFrontRight = 1U,
  kFork = 2U,
};

enum class TravelDirection
{
  kForward,
  kReverse,
  // With no reviewed travel direction, both longitudinal ends remain guarded.
  kStationary,
};

enum class LoadState
{
  kEmpty,
  kLoaded,
};

constexpr std::size_t kOleiSensorCount = 3U;

constexpr std::uint32_t kFrontLeftStaleHold = 1U << 0U;
constexpr std::uint32_t kFrontRightStaleHold = 1U << 1U;
constexpr std::uint32_t kForkStaleHold = 1U << 2U;
constexpr std::uint32_t kFrontObstacleHold = 1U << 3U;
constexpr std::uint32_t kRearObstacleHold = 1U << 4U;
constexpr std::uint32_t kLeftObstacleHold = 1U << 5U;
constexpr std::uint32_t kRightObstacleHold = 1U << 6U;

struct NearFieldConfig
{
  // Durations use a steady clock; distance values are metres in base_footprint.
  std::chrono::nanoseconds source_timeout{};
  std::chrono::nanoseconds resume_clear_duration{};
  double front_stop_m{};
  double front_resume_m{};
  double rear_stop_m{};
  double rear_resume_m{};
  double lateral_stop_m{};
  double lateral_resume_m{};
  double self_filter_margin_m{};
  std::array<std::string, kOleiSensorCount> sensor_names;
  std::vector<Point2> empty_footprint;
  std::vector<Point2> loaded_footprint;
};

struct NearFieldDecision
{
  bool hold_required{true};
  std::uint32_t hold_mask{};
  // Increments on every effective hold-mask transition, including a hold pulse
  // that downstream arbitration may not sample directly.
  std::uint64_t revision{};
  std::array<bool, kOleiSensorCount> sensor_fresh{};
  std::array<std::size_t, kOleiSensorCount> retained_point_count{};
  bool obstacle_clear_pending{false};
};

class NearFieldGuard final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit NearFieldGuard(NearFieldConfig config);

  // Each scan must already be transformed to base_footprint and stamped in the
  // same steady-clock domain used by evaluate(). Invalid or regressing samples
  // are rejected and invalidate that sensor so the next decision fails closed.
  bool update_sensor(
    SensorIndex sensor, TimePoint stamp,
    std::vector<Point2> points_base);

  // A rejected ROS scan must revoke the previous observation immediately;
  // retaining it until timeout could briefly grant motion from invalid input.
  bool invalidate_sensor(SensorIndex sensor) noexcept;

  NearFieldDecision evaluate(
    TimePoint now, TravelDirection direction, LoadState load_state);

  std::uint64_t revision() const noexcept;

private:
  struct SensorState
  {
    bool valid{false};
    TimePoint stamp{};
    std::optional<TimePoint> last_received_stamp;
    std::vector<Point2> points;
  };

  struct Bounds
  {
    double min_x{};
    double max_x{};
    double min_y{};
    double max_y{};
  };

  static bool finite_point(const Point2 & point) noexcept;
  static bool point_in_or_near_polygon(
    const Point2 & point, const std::vector<Point2> & polygon,
    double margin_m) noexcept;
  static Bounds bounds_of(const std::vector<Point2> & polygon) noexcept;

  std::uint32_t obstacle_mask(
    const std::vector<Point2> & footprint, const Bounds & bounds,
    TravelDirection direction, bool use_resume_envelope,
    std::array<std::size_t, kOleiSensorCount> & retained_counts) const noexcept;
  void update_revision(std::uint32_t hold_mask) noexcept;

  NearFieldConfig config_;
  Bounds empty_bounds_;
  Bounds loaded_bounds_;
  std::array<SensorState, kOleiSensorCount> sensors_;
  std::optional<TimePoint> last_evaluation_time_;
  bool obstacle_latched_{false};
  std::uint32_t latched_obstacle_mask_{};
  std::optional<TimePoint> clear_since_;
  std::optional<std::uint32_t> previous_hold_mask_;
  std::uint64_t revision_{};
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__NEAR_FIELD_GUARD_HPP_
