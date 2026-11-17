#include <gtest/gtest.h>

#include <algorithm>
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

#include "tjy_forklift_sensors/olei_udp_runtime.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

using namespace std::chrono_literals;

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

void put_u16(std::vector<std::uint8_t> & bytes, std::size_t offset, std::uint16_t value)
{
  bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
  bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

void put_u32(std::vector<std::uint8_t> & bytes, std::size_t offset, std::uint32_t value)
{
  bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
  bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
  bytes[offset + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
  bytes[offset + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

std::vector<std::uint8_t> packet(
  std::uint16_t first_index, std::uint16_t count, std::uint32_t uptime_ms)
{
  constexpr std::size_t kHeaderSize = 40U;
  constexpr std::size_t kPointSize = 8U;
  std::vector<std::uint8_t> output(
    kHeaderSize + static_cast<std::size_t>(count) * kPointSize, 0U);
  put_u32(output, 0U, 0xFEF0010FU);
  put_u16(output, 4U, 0x0200U);
  output[6U] = 1U;
  output[7U] = 'O';
  output[8U] = 'L';
  output[9U] = 'E';
  const std::string model = "VBD1-10";
  std::copy(model.begin(), model.end(), output.begin() + 10);
  put_u32(output, 28U, uptime_ms);
  put_u16(output, 32U, 900U);
  for (std::uint16_t point = 0U; point < count; ++point) {
    const auto index = static_cast<std::uint16_t>(first_index + point);
    const auto offset = kHeaderSize + static_cast<std::size_t>(point) * kPointSize;
    put_u16(output, offset, static_cast<std::uint16_t>(index * 20U));
    put_u16(output, offset + 2U, 1000U);
    put_u16(output, offset + 4U, index);
  }
  return output;
}

class FakeSource final : public sensors::OleiDatagramSource
{
public:
  bool open(std::string & detail) override
  {
    ++open_calls;
    open_state = open_succeeds;
    detail = open_succeeds ? "fake open" : "injected open failure";
    return open_succeeds;
  }

  void close() noexcept override
  {
    ++close_calls;
    open_state = false;
  }

  bool is_open() const noexcept override {return open_state;}

  sensors::OleiDatagramReadResult receive() override
  {
    ++receive_calls;
    if (reads.empty()) {
      return {
        sensors::OleiDatagramReadState::kWouldBlock, std::nullopt,
        "fake queue empty"};
    }
    auto result = std::move(reads.front());
    reads.pop_front();
    return result;
  }

  bool open_succeeds{true};
  bool open_state{false};
  std::size_t open_calls{};
  std::size_t close_calls{};
  std::size_t receive_calls{};
  std::deque<sensors::OleiDatagramReadResult> reads;
};

struct RuntimeFixture
{
  sensors::SensorConfiguration config{
    sensors::parse_sensor_configuration_text(baseline())};
  std::vector<FakeSource *> fake;
  std::vector<std::unique_ptr<sensors::OleiDatagramSource>> sources;

  RuntimeFixture()
  {
    for (std::size_t index = 0U; index < config.olei_near_field.sensors.size(); ++index) {
      auto source = std::make_unique<FakeSource>();
      fake.push_back(source.get());
      sources.push_back(std::move(source));
    }
  }
};

sensors::OleiUdpDatagram datagram(
  const sensors::OleiSensorConfig & sensor, std::vector<std::uint8_t> bytes,
  std::int32_t stamp_sec, sensors::OleiUdpRuntime::TimePoint received_at,
  std::uint32_t stamp_nanosec = 0U)
{
  sensors::OleiUdpDatagram output;
  output.bytes = std::move(bytes);
  output.source_ip = sensor.network.device_ip;
  output.source_port = 5000U;
  output.destination_ip = sensor.network.destination_ip;
  output.destination_port = sensor.network.destination_ports.front();
  output.source_stamp.sec = stamp_sec;
  output.source_stamp.nanosec = stamp_nanosec;
  output.received_at = received_at;
  return output;
}

sensors::OleiDatagramReadResult available(sensors::OleiUdpDatagram input)
{
  return {
    sensors::OleiDatagramReadState::kDatagram, std::move(input),
    "fake datagram"};
}

}  // namespace

TEST(OleiUdpRuntime, DisabledConfigurationCannotOpenAnySource)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = false;
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  EXPECT_FALSE(runtime.activate(sensors::OleiUdpRuntime::TimePoint(1s), detail));
  EXPECT_NE(detail.find("disabled"), std::string::npos);
  for (const auto * source : fixture.fake) {
    EXPECT_EQ(source->open_calls, 0U);
    EXPECT_EQ(source->receive_calls, 0U);
  }
  ASSERT_EQ(runtime.health().size(), 3U);
  EXPECT_EQ(runtime.health()[0].state, sensors::OleiChannelState::kDisabled);
}

TEST(OleiUdpRuntime, SocketActivationIsAllOrNone)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  fixture.fake[1]->open_succeeds = false;
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  EXPECT_FALSE(runtime.activate(sensors::OleiUdpRuntime::TimePoint(2s), detail));
  EXPECT_FALSE(runtime.active());
  EXPECT_EQ(fixture.fake[0]->open_calls, 1U);
  EXPECT_EQ(fixture.fake[1]->open_calls, 1U);
  EXPECT_EQ(fixture.fake[2]->open_calls, 0U);
  for (const auto * source : fixture.fake) {
    EXPECT_FALSE(source->is_open());
  }
  EXPECT_EQ(runtime.health()[0].reason, sensors::OleiChannelReason::kStartupAborted);
  EXPECT_EQ(runtime.health()[1].reason, sensors::OleiChannelReason::kSocketOpenFailed);
  EXPECT_EQ(runtime.health()[2].reason, sensors::OleiChannelReason::kStartupAborted);
}

TEST(OleiUdpRuntime, PublishesThreeIndependentSourceIdentifiedScans)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  const auto start = sensors::OleiUdpRuntime::TimePoint(10s);
  for (std::size_t index = 0U; index < fixture.fake.size(); ++index) {
    fixture.fake[index]->reads.push_back(available(datagram(
          fixture.config.olei_near_field.sensors[index], packet(0U, 1800U, 1000U),
          static_cast<std::int32_t>(100 + index), start + 1ms)));
  }
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail)) << detail;
  const auto result = runtime.poll(start + 2ms);
  ASSERT_EQ(result.scans.size(), 3U);
  ASSERT_EQ(result.health.size(), 3U);
  for (std::size_t index = 0U; index < result.health.size(); ++index) {
    EXPECT_EQ(result.scans[index].sensor_index, index);
    EXPECT_EQ(
      result.scans[index].scan.header.frame_id,
      fixture.config.olei_near_field.sensors[index].frame_id);
    EXPECT_EQ(result.health[index].state, sensors::OleiChannelState::kReady);
    EXPECT_EQ(result.health[index].reason, sensors::OleiChannelReason::kNone);
    EXPECT_TRUE(result.health[index].socket_open);
    EXPECT_TRUE(result.health[index].source_identity_valid);
    EXPECT_TRUE(result.health[index].scan_valid);
    EXPECT_FALSE(result.health[index].fault_latched);
    EXPECT_EQ(result.health[index].datagrams_received, 1U);
    EXPECT_EQ(result.health[index].scans_published, 1U);
    EXPECT_EQ(result.health[index].scan_revision, 1U);
  }
}

TEST(OleiUdpRuntime, AcceptsReceiveCompletedJustAfterPollEntry)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  const auto start = sensors::OleiUdpRuntime::TimePoint(15s);
  for (std::size_t index = 0U; index < fixture.fake.size(); ++index) {
    fixture.fake[index]->reads.push_back(available(datagram(
          fixture.config.olei_near_field.sensors[index], packet(0U, 1800U, 1500U),
          static_cast<std::int32_t>(150 + index), start + 10ms)));
  }
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto result = runtime.poll(start + 1ms);
  ASSERT_EQ(result.scans.size(), 3U);
  for (const auto & health : result.health) {
    EXPECT_EQ(health.state, sensors::OleiChannelState::kReady);
    EXPECT_FALSE(health.fault_latched);
  }
}

TEST(OleiUdpRuntime, KeepsReadyWhileAssemblingTheNextScan)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  fixture.config.olei_near_field.udp_runtime.max_datagrams_per_sensor_cycle = 1U;
  const auto start = sensors::OleiUdpRuntime::TimePoint(16s);
  const auto & sensor = fixture.config.olei_near_field.sensors[0];
  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(0U, 1800U, 1600U), 160, start + 1ms)));
  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(0U, 900U, 1610U), 160, start + 2ms, 10000000U)));

  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  const auto ready = runtime.poll(start + 1ms);
  ASSERT_EQ(ready.scans.size(), 1U);
  ASSERT_EQ(ready.health[0].state, sensors::OleiChannelState::kReady);

  // 完整扫描仍在新鲜租约内时，下一圈的内部拼装不能把对外健康状态
  // 降回COLLECTING；否则低频健康心跳会随机把正常雷达判成未就绪。
  const auto next_scan_collecting = runtime.poll(start + 2ms);
  EXPECT_TRUE(next_scan_collecting.scans.empty());
  EXPECT_EQ(next_scan_collecting.health[0].state, sensors::OleiChannelState::kReady);
  EXPECT_EQ(next_scan_collecting.health[0].reason, sensors::OleiChannelReason::kNone);
  EXPECT_TRUE(next_scan_collecting.health[0].scan_valid);
  EXPECT_FALSE(next_scan_collecting.health[0].fault_latched);
}

TEST(OleiUdpRuntime, AcceptsReceiveTimeAdvancedDuringBoundedPollWork)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  const auto start = sensors::OleiUdpRuntime::TimePoint(17s);
  fixture.fake[0]->reads.push_back(available(datagram(
        fixture.config.olei_near_field.sensors[0], packet(0U, 1800U, 1700U),
        170, start + 100ms)));
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));

  const auto result = runtime.poll(start + 1ms);
  ASSERT_EQ(result.scans.size(), 1U);
  EXPECT_EQ(result.health[0].state, sensors::OleiChannelState::kReady);
  EXPECT_EQ(result.health[0].reason, sensors::OleiChannelReason::kNone);
  EXPECT_TRUE(result.health[0].scan_valid);
  EXPECT_FALSE(result.health[0].fault_latched);
}

TEST(OleiUdpRuntime, WrongPeerFaultsOnlyItsBoundedChannelAndProcessStaysActive)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  const auto start = sensors::OleiUdpRuntime::TimePoint(20s);
  for (std::size_t index = 0U; index < fixture.fake.size(); ++index) {
    auto input = datagram(
      fixture.config.olei_near_field.sensors[index], packet(0U, 1800U, 2000U),
      static_cast<std::int32_t>(200 + index), start + 1ms);
    if (index == 0U) {
      input.source_ip = fixture.config.olei_near_field.sensors[1].network.device_ip;
    }
    fixture.fake[index]->reads.push_back(available(std::move(input)));
  }
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  const auto result = runtime.poll(start + 2ms);
  EXPECT_TRUE(runtime.active());
  ASSERT_EQ(result.scans.size(), 2U);
  EXPECT_EQ(result.health[0].state, sensors::OleiChannelState::kFault);
  EXPECT_EQ(result.health[0].reason, sensors::OleiChannelReason::kSourceIdentity);
  EXPECT_TRUE(result.health[0].fault_latched);
  EXPECT_EQ(result.health[0].datagrams_rejected, 1U);
  EXPECT_EQ(result.health[1].state, sensors::OleiChannelState::kReady);
  EXPECT_EQ(result.health[2].state, sensors::OleiChannelState::kReady);
}

TEST(OleiUdpRuntime, ReceiveBudgetIsPerSensorAndCompletedScanExpiresAtLease)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  fixture.config.olei_near_field.udp_runtime.max_datagrams_per_sensor_cycle = 1U;
  const auto start = sensors::OleiUdpRuntime::TimePoint(30s);
  for (std::size_t index = 0U; index < fixture.fake.size(); ++index) {
    const auto & sensor = fixture.config.olei_near_field.sensors[index];
    fixture.fake[index]->reads.push_back(available(datagram(
          sensor, packet(0U, 900U, 3000U), static_cast<std::int32_t>(300 + index),
          start + 1ms, 1U)));
    auto second = datagram(
      sensor, packet(900U, 900U, 3010U), static_cast<std::int32_t>(300 + index),
      start + 2ms, 2U);
    fixture.fake[index]->reads.push_back(available(std::move(second)));
  }
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  const auto collecting = runtime.poll(start + 1ms);
  EXPECT_TRUE(collecting.scans.empty());
  for (const auto & health : collecting.health) {
    EXPECT_EQ(health.state, sensors::OleiChannelState::kCollecting);
  }
  const auto ready = runtime.poll(start + 2ms);
  EXPECT_EQ(ready.scans.size(), 3U);
  for (const auto * source : fixture.fake) {
    EXPECT_EQ(source->receive_calls, 2U);
  }

  const auto stale = runtime.poll(start + 302ms);
  EXPECT_TRUE(runtime.active());
  for (const auto & health : stale.health) {
    EXPECT_EQ(health.state, sensors::OleiChannelState::kStale);
    EXPECT_EQ(health.reason, sensors::OleiChannelReason::kSourceStale);
    EXPECT_FALSE(health.scan_valid);
    EXPECT_FALSE(health.fault_latched);
  }
}

TEST(OleiUdpRuntime, ProtocolAndIoFailuresLatchWithoutTerminatingOtherChannels)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  const auto start = sensors::OleiUdpRuntime::TimePoint(40s);
  auto malformed = datagram(
    fixture.config.olei_near_field.sensors[0], std::vector<std::uint8_t>(40U, 0U),
    500, start + 1ms);
  fixture.fake[0]->reads.push_back(available(std::move(malformed)));
  fixture.fake[1]->reads.push_back({
      sensors::OleiDatagramReadState::kError, std::nullopt, "injected receive failure"});
  fixture.fake[2]->reads.push_back(available(datagram(
        fixture.config.olei_near_field.sensors[2], packet(0U, 1800U, 4000U),
        502, start + 1ms)));

  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  const auto result = runtime.poll(start + 2ms);
  EXPECT_TRUE(runtime.active());
  ASSERT_EQ(result.scans.size(), 1U);
  EXPECT_EQ(result.scans.front().sensor_index, 2U);
  EXPECT_EQ(result.health[0].reason, sensors::OleiChannelReason::kPacketTooShort);
  EXPECT_EQ(result.health[1].reason, sensors::OleiChannelReason::kSocketIo);
  EXPECT_EQ(result.health[2].state, sensors::OleiChannelState::kReady);

  const auto again = runtime.poll(start + 3ms);
  EXPECT_EQ(again.health[0].reason, sensors::OleiChannelReason::kPacketTooShort);
  EXPECT_EQ(again.health[1].reason, sensors::OleiChannelReason::kSocketIo);
}

TEST(OleiUdpRuntime, PacketLossCannotRenewCompleteScanLeaseAndRecoversWithoutRestart)
{
  RuntimeFixture fixture;
  fixture.config.olei_near_field.udp_runtime.enabled = true;
  fixture.config.olei_near_field.udp_runtime.max_datagrams_per_sensor_cycle = 1U;
  const auto start = sensors::OleiUdpRuntime::TimePoint(50s);
  const auto & sensor = fixture.config.olei_near_field.sensors[0];
  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(0U, 1800U, 1000U), 500, start + 1ms, 1000000U)));
  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(0U, 600U, 1067U), 500, start + 67ms, 67000000U)));
  // The middle datagram never arrives.
  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(1200U, 600U, 1107U), 500, start + 107ms, 107000000U)));
  sensors::OleiUdpRuntime runtime(fixture.config, std::move(fixture.sources));
  std::string detail;
  ASSERT_TRUE(runtime.activate(start, detail));
  ASSERT_EQ(runtime.poll(start + 1ms).scans.size(), 1U);
  EXPECT_TRUE(runtime.poll(start + 67ms).scans.empty());
  const auto gap = runtime.poll(start + 107ms);
  EXPECT_TRUE(gap.scans.empty());
  EXPECT_EQ(gap.health[0].scan_revision, 1U);
  EXPECT_FALSE(gap.health[0].fault_latched);
  const auto stale = runtime.poll(start + 302ms);
  EXPECT_TRUE(stale.scans.empty());
  EXPECT_FALSE(stale.health[0].scan_valid);
  EXPECT_EQ(stale.health[0].state, sensors::OleiChannelState::kStale);
  EXPECT_FALSE(stale.health[0].fault_latched);

  fixture.fake[0]->reads.push_back(available(datagram(
        sensor, packet(0U, 1800U, 1401U), 500, start + 401ms, 401000000U)));
  const auto recovered = runtime.poll(start + 401ms);
  EXPECT_TRUE(runtime.active());
  ASSERT_EQ(recovered.scans.size(), 1U);
  EXPECT_EQ(recovered.health[0].scan_revision, 2U);
  EXPECT_TRUE(recovered.health[0].scan_valid);
  EXPECT_FALSE(recovered.health[0].fault_latched);
  EXPECT_EQ(recovered.health[0].state, sensors::OleiChannelState::kReady);
}
