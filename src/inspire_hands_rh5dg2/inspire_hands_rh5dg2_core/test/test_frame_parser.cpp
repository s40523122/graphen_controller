#include <gtest/gtest.h>

#include <vector>

#include "inspire_hands_rh5dg2_core/frame_parser.hpp"
#include "test_util.hpp"

namespace ih = inspire_hands_rh5dg2;
using test_util::Bytes;

namespace {

struct Received {
  uint8_t id;
  uint8_t cmd;
  uint16_t address;
  Bytes data;
};

class FrameParserTest : public ::testing::Test {
protected:
  ih::FrameParser parser{[this](const ih::Frame & f) {
      frames.push_back({f.id, f.cmd, f.address, Bytes(f.data, f.data + f.data_len)});
    }};
  std::vector<Received> frames;

  void feed(const Bytes & b) {parser.feed(b.data(), b.size());}
};

}  // namespace

TEST_F(FrameParserTest, SingleFrame)
{
  feed(test_util::response(1, ih::kCmdRead, 0x0470, {0x10, 0x20}));
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].id, 1);
  EXPECT_EQ(frames[0].cmd, ih::kCmdRead);
  EXPECT_EQ(frames[0].address, 0x0470);
  EXPECT_EQ(frames[0].data, (Bytes{0x10, 0x20}));
  EXPECT_EQ(parser.bytes_dropped(), 0u);
}

TEST_F(FrameParserTest, LeadingNoise)
{
  Bytes b{0x00, 0x90, 0x12, 0xEB};
  const auto f = test_util::write_ack(1, 0x0438);
  b.insert(b.end(), f.begin(), f.end());
  feed(b);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].address, 0x0438);
  EXPECT_EQ(parser.bytes_dropped(), 4u);
}

TEST_F(FrameParserTest, ByteByByte)
{
  const auto f = test_util::response(
    1, ih::kCmdRead, 3000, test_util::register_data(ih::reg::kTactileBlockRegisters, 7));
  for (const auto byte : f) {
    parser.feed(&byte, 1);
  }
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data.size(), ih::kTactileBlockBytes);
}

TEST_F(FrameParserTest, LargestStateFrame)
{
  feed(test_util::response(
      1, ih::kCmdRead, ih::reg::kStateBlock,
      test_util::register_data(ih::reg::kStateBlockRegisters, 0)));
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data.size(), ih::kStateBlockBytes);
}

TEST_F(FrameParserTest, ChecksumErrorThenRecover)
{
  auto bad = test_util::write_ack(1, 0x0438);
  bad.back() ^= 0xFF;
  const auto good = test_util::write_ack(1, 0x0454);
  Bytes b = bad;
  b.insert(b.end(), good.begin(), good.end());
  feed(b);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].address, 0x0454);
  EXPECT_EQ(parser.checksum_errors(), 1u);
}

TEST_F(FrameParserTest, TwoFramesInOneChunk)
{
  auto b = test_util::write_ack(1, 0x0438);
  const auto second = test_util::write_ack(2, 0x0454);
  b.insert(b.end(), second.begin(), second.end());
  feed(b);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[1].id, 2);
}

TEST_F(FrameParserTest, ResetDiscardsPartial)
{
  const auto f = test_util::write_ack(1, 0x0438);
  parser.feed(f.data(), 5);
  parser.reset();
  feed(f);
  ASSERT_EQ(frames.size(), 1u);
}
