#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tjy_forklift_sensors/h30_serial_runtime.hpp"

namespace sensors = tjy_forklift_sensors;
using namespace std::chrono_literals;

namespace
{

std::string baseline()
{
  std::ifstream stream(TJY_SENSOR_CONFIG_PATH);
  if (!stream) {
    throw std::runtime_error("cannot read test sensor configuration");
  }
  std::ostringstream output;
  output << stream.rdbuf();
  return output.str();
}

void put_u16(std::vector<std::uint8_t> & bytes, std::uint16_t value)
{
  bytes.push_back(static_cast<std::uint8_t>(value));
  bytes.push_back(static_cast<std::uint8_t>(value >> 8U));
}

void put_s32(std::vector<std::uint8_t> & bytes, std::int32_t value)
{
  const auto bits = static_cast<std::uint32_t>(value);
  for (unsigned shift = 0U; shift < 32U; shift += 8U) {
    bytes.push_back(static_cast<std::uint8_t>(bits >> shift));
  }
}

std::vector<std::uint8_t> frame()
{
  std::vector<std::uint8_t> payload;
  for (const auto id : {0x10U, 0x20U}) {
    payload.push_back(static_cast<std::uint8_t>(id));
    payload.push_back(12U);
    put_s32(payload, 1000000);
    put_s32(payload, 2000000);
    put_s32(payload, 3000000);
  }
  std::vector<std::uint8_t> bytes{0x59U, 0x53U};
  put_u16(bytes, 7U);
  bytes.push_back(static_cast<std::uint8_t>(payload.size()));
  bytes.insert(bytes.end(), payload.begin(), payload.end());
  std::uint8_t ck1{};
  std::uint8_t ck2{};
  for (std::size_t index = 2U; index < bytes.size(); ++index) {
    ck1 = static_cast<std::uint8_t>(ck1 + bytes[index]);
    ck2 = static_cast<std::uint8_t>(ck2 + ck1);
  }
  bytes.push_back(ck1);
  bytes.push_back(ck2);
  return bytes;
}

void refresh_checksum(std::vector<std::uint8_t> & bytes)
{
  std::uint8_t ck1{};
  std::uint8_t ck2{};
  for (std::size_t index = 2U; index + 2U < bytes.size(); ++index) {
    ck1 = static_cast<std::uint8_t>(ck1 + bytes[index]);
    ck2 = static_cast<std::uint8_t>(ck2 + ck1);
  }
  bytes[bytes.size() - 2U] = ck1;
  bytes.back() = ck2;
}

class FakeSource final : public sensors::H30ByteSource
{
public:
  bool open(std::string & detail) override
  {
    ++open_calls;
    opened = open_succeeds;
    detail = opened ? "fake open" : "injected open failure";
    return opened;
  }
  void close() noexcept override {opened = false; ++close_calls;}
  bool is_open() const noexcept override {return opened;}
  sensors::H30SerialReadResult read(std::size_t maximum_bytes) override
  {
    ++read_calls;
    last_budget = maximum_bytes;
    if (reads.empty()) {
      return {sensors::H30SerialReadState::kWouldBlock, std::nullopt, "empty"};
    }
    auto result = std::move(reads.front());
    reads.pop_front();
    return result;
  }

  bool open_succeeds{true};
  bool opened{};
  std::size_t open_calls{};
  std::size_t close_calls{};
  std::size_t read_calls{};
  std::size_t last_budget{};
  std::deque<sensors::H30SerialReadResult> reads;
};

sensors::H30SerialReadResult data_at(
  sensors::H30SerialRuntime::TimePoint received_at, std::int32_t stamp_sec)
{
  sensors::H30SerialChunk chunk;
  chunk.bytes = frame();
  chunk.source_stamp.sec = stamp_sec;
  chunk.received_at = received_at;
  return {sensors::H30SerialReadState::kData, std::move(chunk), "data"};
}

sensors::H30SerialReadResult two_frames_at(
  sensors::H30SerialRuntime::TimePoint received_at, std::int32_t stamp_sec)
{
  auto result = data_at(received_at, stamp_sec);
  const auto second = frame();
  result.chunk->bytes.insert(
    result.chunk->bytes.end(), second.begin(), second.end());
  return result;
}

sensors::H30SerialReadResult false_header_then_frame_at(
  sensors::H30SerialRuntime::TimePoint received_at, std::int32_t stamp_sec)
{
  auto result = data_at(received_at, stamp_sec);
  result.chunk->bytes.insert(
    result.chunk->bytes.begin(),
    {0x59U, 0x53U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U});
  return result;
}

}  // namespace

TEST(H30SerialRuntime, InstalledDefaultCannotOpenSerial)
{
  // 断言的是"禁用配置 ⇒ 拒绝激活且绝不打开串口"这一行为，而不是部署态的开关值。
  // 现场窗口 C 翻转 h30.enabled 后，用部署文件本体会让本测试随部署态漂移，故显式禁用。
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = false;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  EXPECT_FALSE(runtime.activate(sensors::H30SerialRuntime::TimePoint(1s), detail));
  EXPECT_EQ(fake->open_calls, 0U);
  EXPECT_EQ(runtime.health().state, sensors::H30RuntimeState::kDisabled);
}

TEST(H30SerialRuntime, PublishesBoundedReceiveOnlySampleThenExpiresLease)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  config.h30_imu.serial_runtime.source_timeout_s = 100e-3;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(10s);
  fake->reads.push_back(data_at(start + 1ms, 100));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail)) << detail;
  auto result = runtime.poll(start + 2ms);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(fake->last_budget, 512U);
  EXPECT_EQ(result.samples.front().header.frame_id, "imu_link");
  EXPECT_EQ(result.samples.front().header.stamp.sec, 100);
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kReady);
  EXPECT_TRUE(result.health.sample_valid);
  EXPECT_EQ(result.health.bytes_received, frame().size());
  EXPECT_EQ(result.health.frames_received, 1U);
  EXPECT_EQ(result.health.samples_published, 1U);

  result = runtime.poll(start + 102ms);
  EXPECT_TRUE(runtime.active());
  EXPECT_TRUE(fake->is_open());
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kStale);
  EXPECT_EQ(result.health.reason, sensors::H30RuntimeReason::kSourceStale);
  EXPECT_FALSE(result.health.sample_valid);
}

TEST(H30SerialRuntime, AcceptsReadCompletedJustAfterPollEntry)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(15s);
  fake->reads.push_back(data_at(start + 10ms, 150));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto result = runtime.poll(start + 1ms);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kReady);
  EXPECT_FALSE(result.health.fault_latched);
}

TEST(H30SerialRuntime, SynchronizesWhenSerialOpensMidFrame)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(16s);
  fake->reads.push_back(false_header_then_frame_at(start + 1ms, 160));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto result = runtime.poll(start + 2ms);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kReady);
  EXPECT_EQ(result.health.frames_rejected, 0U);
  EXPECT_FALSE(result.health.fault_latched);
}

TEST(H30SerialRuntime, ToleratesSchedulingBiasBetweenPollEntryAndRead)
{
  // 2026-10-27 19:01 实车假阳性回归：received_at 是在 read() 内部用 steady_clock 采样的，
  // 必然晚于 poll 入口的 now。高负载下（nav2 八节点启动）该差值可超过
  // maximum_future_skew_s(50ms)，旧实现据此 latch 永久 FAULT，导致 /imu 再次静默。
  // steady_clock 单调不可跳变，正偏只能是调度伪影，因此必须容忍：数据照常发布。
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(17s);
  fake->reads.push_back(data_at(start + 100ms, 170));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto result = runtime.poll(start + 1ms);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kReady);
  EXPECT_FALSE(result.health.fault_latched);
  EXPECT_TRUE(result.health.sample_valid);
}

TEST(H30SerialRuntime, LatchesIoFaultWithoutTerminatingRuntime)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  fake->reads.push_back({
      sensors::H30SerialReadState::kError, std::nullopt, "injected read failure"});
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(sensors::H30SerialRuntime::TimePoint(20s), detail));
  const auto result = runtime.poll(sensors::H30SerialRuntime::TimePoint(20s + 1ms));
  EXPECT_TRUE(runtime.active());
  EXPECT_TRUE(fake->is_open());
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kFault);
  EXPECT_EQ(result.health.reason, sensors::H30RuntimeReason::kSerialIo);
  EXPECT_TRUE(result.health.fault_latched);
}

TEST(H30SerialRuntime, LatchedFaultCannotBeClearedByLaterValidBytes)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(25s);
  fake->reads.push_back({
      sensors::H30SerialReadState::kError, std::nullopt, "injected read failure"});
  fake->reads.push_back(data_at(start + 2ms, 101));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto fault = runtime.poll(start + 1ms);
  ASSERT_TRUE(fault.health.fault_latched);
  const auto after_valid_bytes = runtime.poll(start + 3ms);

  EXPECT_TRUE(runtime.active());
  EXPECT_TRUE(fake->is_open());
  EXPECT_TRUE(after_valid_bytes.samples.empty());
  EXPECT_EQ(after_valid_bytes.health.state, sensors::H30RuntimeState::kFault);
  EXPECT_EQ(after_valid_bytes.health.reason, sensors::H30RuntimeReason::kSerialIo);
  EXPECT_FALSE(after_valid_bytes.health.sample_valid);
  EXPECT_TRUE(after_valid_bytes.health.fault_latched);
  EXPECT_EQ(after_valid_bytes.health.samples_published, 0U);
}

TEST(H30SerialRuntime, AssignsMonotonicHostAnchoredTimesToBackloggedFrames)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(30s);
  fake->reads.push_back(two_frames_at(start + 1ms, 100));
  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  const auto result = runtime.poll(start + 2ms);
  ASSERT_EQ(result.samples.size(), 2U);
  EXPECT_EQ(result.samples[0].header.stamp.sec, 99);
  EXPECT_EQ(result.samples[0].header.stamp.nanosec, 995000000U);
  EXPECT_EQ(result.samples[1].header.stamp.sec, 100);
  EXPECT_EQ(result.samples[1].header.stamp.nanosec, 0U);
  EXPECT_EQ(result.health.frames_received, 2U);
  EXPECT_EQ(result.health.samples_published, 2U);
}

TEST(H30SerialRuntime, DropsOnlyOverlappingOldSampleFromNextBacklogBatch)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(30s);
  fake->reads.push_back(data_at(start + 1ms, 100));
  auto backlog = two_frames_at(start + 2ms, 100);
  backlog.chunk->source_stamp.nanosec = 4000000U;
  fake->reads.push_back(std::move(backlog));

  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  ASSERT_EQ(runtime.poll(start + 1ms).samples.size(), 1U);

  // 第二批名义时间为99.999 s和100.004 s。前者与上一批100.000 s重叠，
  // 只丢弃旧样本；后者时间已前进，必须继续发布且不得锁存永久故障。
  const auto result = runtime.poll(start + 2ms);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(result.samples.front().header.stamp.sec, 100);
  EXPECT_EQ(result.samples.front().header.stamp.nanosec, 4000000U);
  EXPECT_EQ(result.health.frames_received, 2U);
  EXPECT_EQ(result.health.samples_published, 2U);
  EXPECT_EQ(result.health.frames_rejected, 1U);
  EXPECT_EQ(result.health.state, sensors::H30RuntimeState::kReady);
  EXPECT_TRUE(result.health.sample_valid);
  EXPECT_FALSE(result.health.fault_latched);
}

TEST(H30SerialRuntime, TransientFrameRejectKeepsPublishing)
{
  // 2026-10-27 实车根因回归：单帧 checksum 失败（约 6e-5 误码率）绝不能 latch 永久故障。
  // 旧行为：一次坏帧 -> fault_latched -> samples 被清空 -> /imu 永久静默，只能重启节点。
  // 新行为：坏帧丢弃并计数，状态不变；下一帧好帧照常发布。
  // 注意：解码器在首次成功同步前按设计不报 rejects，故序列为 好帧 -> 坏帧 -> 好帧。
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(30s);

  auto corrupt = data_at(start + 2ms, 112);
  ASSERT_GT(corrupt.chunk->bytes.size(), 10U);
  // 翻转载荷中一个字节，使 CK1/CK2 不再匹配（帧结构完好，仅校验失败）。
  corrupt.chunk->bytes[10] =
    static_cast<std::uint8_t>(corrupt.chunk->bytes[10] ^ 0xFFU);

  fake->reads.push_back(data_at(start + 1ms, 111));
  fake->reads.push_back(std::move(corrupt));
  fake->reads.push_back(data_at(start + 3ms, 113));

  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto synced = runtime.poll(start + 1ms);
  ASSERT_EQ(synced.samples.size(), 1U);
  EXPECT_FALSE(synced.health.fault_latched);

  const auto rejected = runtime.poll(start + 2ms);
  EXPECT_GE(rejected.health.frames_rejected, 1U);
  EXPECT_TRUE(rejected.samples.empty());
  EXPECT_FALSE(rejected.health.fault_latched);

  const auto recovered = runtime.poll(start + 3ms);
  ASSERT_EQ(recovered.samples.size(), 1U);
  EXPECT_TRUE(recovered.health.sample_valid);
  EXPECT_FALSE(recovered.health.fault_latched);
  EXPECT_EQ(recovered.health.samples_published, 2U);
  EXPECT_EQ(recovered.health.frames_received, 2U);
}

TEST(H30SerialRuntime, StructuralFrameRejectStillLatchesFault)
{
  auto config = sensors::parse_sensor_configuration_text(baseline());
  config.h30_imu.serial_runtime.enabled = true;
  auto source = std::make_unique<FakeSource>();
  auto * fake = source.get();
  const auto start = sensors::H30SerialRuntime::TimePoint(40s);

  auto malformed = data_at(start + 2ms, 122);
  // TID=0结构上非法；重新计算checksum，证明失败不是瞬态校验误码。
  malformed.chunk->bytes[2] = 0U;
  malformed.chunk->bytes[3] = 0U;
  refresh_checksum(malformed.chunk->bytes);
  fake->reads.push_back(data_at(start + 1ms, 121));
  fake->reads.push_back(std::move(malformed));
  fake->reads.push_back(data_at(start + 3ms, 123));

  sensors::H30SerialRuntime runtime(std::move(config), std::move(source));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  ASSERT_EQ(runtime.poll(start + 1ms).samples.size(), 1U);

  const auto rejected = runtime.poll(start + 2ms);
  EXPECT_TRUE(rejected.samples.empty());
  EXPECT_TRUE(rejected.health.fault_latched);
  EXPECT_EQ(rejected.health.state, sensors::H30RuntimeState::kFault);
  EXPECT_EQ(rejected.health.reason, sensors::H30RuntimeReason::kTid);

  const auto later = runtime.poll(start + 3ms);
  EXPECT_TRUE(later.samples.empty());
  EXPECT_TRUE(later.health.fault_latched);
}
