#include <gtest/gtest.h>

#include <sstream>
#include <stdexcept>
#include <string>

#include "tjy_forklift_hardware/candump.hpp"

namespace hw = tjy_forklift_hardware;

TEST(Candump, ParsesDirectionalSpacedStandardAndExtendedFrames)
{
  const auto standard = hw::parse_candump_line(
    " (1.250000) can_steering RX - - 1A0 [6] 16 4E 00 00 00 00", 1);
  ASSERT_TRUE(standard.has_value());
  EXPECT_EQ(standard->direction, hw::FrameDirection::kReceive);
  EXPECT_EQ(standard->identifier_format, hw::IdentifierFormat::kStandard);
  EXPECT_EQ(standard->dlc, 6);

  const auto extended = hw::parse_candump_line(
    "(1.260000) can_drive_lift RX - - 18FFA2F4 [8] 09 01 D6 0F 5E FF 0B 00", 2);
  ASSERT_TRUE(extended.has_value());
  EXPECT_EQ(extended->identifier_format, hw::IdentifierFormat::kExtended);
  EXPECT_EQ(extended->id, 0x18FFA2F4U);
}

TEST(Candump, CompactRecordsRemainDirectionUnknown)
{
  const auto record = hw::parse_candump_line(
    "(123.5) can0 188#9CFF000000000000", 1);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->direction, hw::FrameDirection::kUnknown);
  EXPECT_EQ(record->kind, hw::FrameKind::kClassicData);
  EXPECT_EQ(record->data.size(), 8U);
}

TEST(Candump, ParsesVisibleRemoteErrorAndFdAsNonData)
{
  EXPECT_EQ(
    hw::parse_candump_line("can0 123#R8", 1)->kind,
    hw::FrameKind::kRemoteRequest);
  EXPECT_EQ(
    hw::parse_candump_line("can0 20000004#0000000000000000", 2)->kind,
    hw::FrameKind::kError);
  EXPECT_EQ(
    hw::parse_candump_line("can0 123##100", 3)->kind,
    hw::FrameKind::kCanFd);
}

TEST(Candump, ParsesRealCandumpErrorFrameAndValidatedDetailLine)
{
  const auto direct = hw::parse_candump_line(
    " (1792989557.489391) can_drive_lift RX - - 20000288 [8] "
    "00 00 02 00 00 00 00 01 ERRORFRAME", 1);
  ASSERT_TRUE(direct.has_value());
  EXPECT_EQ(direct->kind, hw::FrameKind::kError);
  EXPECT_EQ(direct->direction, hw::FrameDirection::kReceive);

  std::istringstream capture(
    " (1792989557.489391) can_drive_lift RX - - 20000288 [8] "
    "00 00 02 00 00 00 00 01 ERRORFRAME\n"
    "\t20000288 [8] 00 00 02 00 00 00 00 01 ERRORFRAME\n");
  const auto parsed = hw::parse_candump_stream(capture, "error.log");
  ASSERT_EQ(parsed.records.size(), 1U);
  EXPECT_EQ(parsed.records.front().kind, hw::FrameKind::kError);
}

TEST(Candump, RejectsContradictoryOrOrphanErrorDetail)
{
  std::istringstream orphan(
    "\t20000288 [8] 00 00 02 00 00 00 00 01 ERRORFRAME\n");
  EXPECT_THROW(hw::parse_candump_stream(orphan, "orphan.log"), std::invalid_argument);

  std::istringstream contradictory(
    " (1.0) can0 RX - - 20000288 [8] 00 00 02 00 00 00 00 01 ERRORFRAME\n"
    "\t20000288 [8] 00 00 03 00 00 00 00 01 ERRORFRAME\n");
  EXPECT_THROW(
    hw::parse_candump_stream(contradictory, "contradictory.log"),
    std::invalid_argument);
}

TEST(Candump, RejectsMalformedPayloadsAndUnsupportedIds)
{
  EXPECT_THROW(hw::parse_candump_line("can0 188#ABC", 1), std::invalid_argument);
  EXPECT_THROW(
    hw::parse_candump_line("can0 188 [8] 00 00", 2), std::invalid_argument);
  EXPECT_THROW(hw::parse_candump_line("can0 12#00", 3), std::invalid_argument);
  EXPECT_THROW(hw::parse_candump_line("can0 1FFFFFFF#00 trailing", 4), std::invalid_argument);
  EXPECT_THROW(hw::parse_candump_line("can0 123#R8junk", 5), std::invalid_argument);
  EXPECT_THROW(hw::parse_candump_line("can0 123##XYZ", 6), std::invalid_argument);
  EXPECT_THROW(hw::parse_candump_line("(nan) can0 123#00", 7), std::invalid_argument);
}

TEST(Candump, RejectsTimestampRegressionAndMixedInterfaces)
{
  std::istringstream regressed(
    "(2.0) can0 RX - - 1A0 [6] 00 00 00 00 00 00\n"
    "(1.0) can0 RX - - 709 [1] 05\n");
  EXPECT_THROW(hw::parse_candump_stream(regressed, "regressed"), std::invalid_argument);

  std::istringstream mixed(
    "(1.0) can0 RX - - 1A0 [6] 00 00 00 00 00 00\n"
    "(2.0) can1 RX - - 709 [1] 05\n");
  EXPECT_THROW(hw::parse_candump_stream(mixed, "mixed"), std::invalid_argument);
}
