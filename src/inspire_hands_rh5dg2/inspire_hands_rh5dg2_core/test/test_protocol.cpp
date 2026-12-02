#include <gtest/gtest.h>

#include "inspire_hands_rh5dg2_core/protocol.hpp"
#include "test_util.hpp"

namespace ih = inspire_hands_rh5dg2;
using test_util::Bytes;

// 期望值由 dexterous_hand_hardware/scripts/hand_serial_test.py 的 build_*_frame() 產生
TEST(Protocol, ReadStateRequest)
{
  const Bytes expected{0xEB, 0x90, 0x01, 0x04, 0x11, 0x70, 0x04, 0xA6, 0x30};
  EXPECT_EQ(ih::build_read_request(1, ih::reg::kStateBlock, ih::kStateBlockBytes), expected);
}

TEST(Protocol, ReadTactileRequest)
{
  const Bytes expected{0xEB, 0x90, 0x02, 0x04, 0x11, 0xB8, 0x0B, 0x44, 0x1E};
  EXPECT_EQ(ih::build_read_request(2, ih::reg::kTactileBlock, ih::kTactileBlockBytes), expected);
}

TEST(Protocol, WriteAnglesRequest)
{
  const ih::JointRaw angles{1650, 1650, 1650, 0, 1650, 0, 1900, 1900, 1900, 1900, 1750, 1600, -1};
  const auto data = ih::encode_joints(angles);
  const Bytes expected{
    0xEB, 0x90, 0x01, 0x1D, 0x12, 0x38, 0x04,
    0x72, 0x06, 0x72, 0x06, 0x72, 0x06, 0x00, 0x00, 0x72, 0x06, 0x00, 0x00,
    0x6C, 0x07, 0x6C, 0x07, 0x6C, 0x07, 0x6C, 0x07, 0xD6, 0x06, 0x40, 0x06, 0xFF, 0xFF,
    0x38};
  EXPECT_EQ(ih::build_write_request(1, ih::reg::kAngleSet, data.data(), data.size()), expected);
}

TEST(Protocol, WriteRequestTooLong)
{
  const Bytes data(ih::kMaxDataSize + 1, 0);
  EXPECT_TRUE(ih::build_write_request(1, 0, data.data(), data.size()).empty());
}

TEST(Protocol, CheckReadResponse)
{
  const uint8_t data[4] = {};
  const ih::Frame ok{1, ih::kCmdRead, 0x0470, data, 4};
  EXPECT_EQ(ih::check_read_response(ok, 1, 0x0470, 4), ih::ResponseError::kNone);
  EXPECT_EQ(ih::check_read_response(ok, 2, 0x0470, 4), ih::ResponseError::kIdMismatch);
  EXPECT_EQ(ih::check_read_response(ok, 1, 0x0471, 4), ih::ResponseError::kAddress);
  EXPECT_EQ(ih::check_read_response(ok, 1, 0x0470, 6), ih::ResponseError::kLength);
  const ih::Frame wrong_cmd{1, ih::kCmdWrite, 0x0470, data, 4};
  EXPECT_EQ(ih::check_read_response(wrong_cmd, 1, 0x0470, 4), ih::ResponseError::kCommand);
}

TEST(Protocol, CheckWriteResponse)
{
  const uint8_t ok_data[1] = {ih::kWriteOk};
  const uint8_t ng_data[1] = {0x00};
  EXPECT_EQ(
    ih::check_write_response({1, ih::kCmdWrite, 0x0438, ok_data, 1}, 1, 0x0438),
    ih::ResponseError::kNone);
  EXPECT_EQ(
    ih::check_write_response({1, ih::kCmdWrite, 0x0438, ng_data, 1}, 1, 0x0438),
    ih::ResponseError::kWriteRejected);
  EXPECT_EQ(
    ih::check_write_response({1, ih::kCmdWrite, 0x0438, ok_data, 0}, 1, 0x0438),
    ih::ResponseError::kLength);
}

TEST(Protocol, DecodeStateBlock)
{
  const auto data = test_util::register_data(ih::reg::kStateBlockRegisters, 100);
  ih::StateBlock s;
  ASSERT_TRUE(ih::decode_state_block(data.data(), data.size(), s));
  // 欄位間隔 14 個暫存器，每個欄位只取前 13 個
  EXPECT_EQ(s.angle[0], 100);
  EXPECT_EQ(s.angle[12], 112);
  EXPECT_EQ(s.force[0], 114);
  EXPECT_EQ(s.current[0], 128);
  EXPECT_EQ(s.error[0], 142);
  EXPECT_EQ(s.status[0], 156);
  EXPECT_EQ(s.temperature[0], 170);
  EXPECT_EQ(s.temperature[12], 182);
  EXPECT_FALSE(ih::decode_state_block(data.data(), data.size() - 2, s));
}

TEST(Protocol, DecodeNegativeAngle)
{
  auto data = test_util::register_data(ih::reg::kStateBlockRegisters, 0);
  data[0] = 0x6A;  // -150 = 0xFF6A
  data[1] = 0xFF;
  ih::StateBlock s;
  ASSERT_TRUE(ih::decode_state_block(data.data(), data.size(), s));
  EXPECT_EQ(s.angle[0], -150);
}

TEST(Protocol, DecodeTactileBlock)
{
  const auto data = test_util::register_data(ih::reg::kTactileBlockRegisters, 0);
  ih::TactileBlock t;
  ASSERT_TRUE(ih::decode_tactile_block(data.data(), data.size(), t));
  // 手指每 5 個暫存器一組
  EXPECT_EQ(t.normal[0], 0);
  EXPECT_EQ(t.tangent[0], 1);
  EXPECT_EQ(t.direction[0], 2);
  EXPECT_EQ(t.normal[4], 20);
  // 掌心從暫存器 25 開始，每 3 個一組
  EXPECT_EQ(t.normal[5], 25);
  EXPECT_EQ(t.normal[7], 31);
  EXPECT_EQ(t.direction[7], 33);
}

TEST(Protocol, SupportedBaudrates)
{
  EXPECT_TRUE(ih::is_supported_baudrate(115200));
  EXPECT_FALSE(ih::is_supported_baudrate(921600));
  EXPECT_FALSE(ih::is_supported_baudrate(12345));
}
