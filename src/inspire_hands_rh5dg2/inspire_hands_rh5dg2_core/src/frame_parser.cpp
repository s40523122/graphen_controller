#include "inspire_hands_rh5dg2_core/frame_parser.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

namespace inspire_hands_rh5dg2 {

FrameParser::FrameParser(FrameCallback callback)
: callback_(std::move(callback)), buffer_(kMaxFrameSize)
{
}

void FrameParser::feed(const uint8_t * data, size_t len)
{
  while (len > 0) {
    const size_t n = std::min(len, buffer_.size() - size_);
    std::memcpy(buffer_.data() + size_, data, n);
    size_ += n;
    data += n;
    len -= n;
    process();
  }
}

void FrameParser::drop(size_t n)
{
  n = std::min(n, size_);
  std::memmove(buffer_.data(), buffer_.data() + n, size_ - n);
  size_ -= n;
  bytes_dropped_ += n;
}

void FrameParser::process()
{
  while (size_ > 0) {
    // 對齊幀頭
    if (buffer_[0] != kResponseHeader0) {
      const auto * begin = buffer_.data();
      const auto * it = std::find(begin + 1, begin + size_, kResponseHeader0);
      drop(static_cast<size_t>(it - begin));
      continue;
    }
    if (size_ < 2) {
      return;
    }
    if (buffer_[1] != kResponseHeader1) {
      drop(1);
      continue;
    }
    if (size_ < kHeaderSize) {
      return;
    }
    const size_t len = buffer_[kLenOffset];
    if (len < kLenOverhead) {
      // 不可能的長度：視為偽幀頭
      drop(2);
      continue;
    }
    const size_t frame_size = kHeaderSize + len + kChecksumSize;
    if (size_ < frame_size) {
      return;
    }
    const uint8_t expected = checksum(buffer_.data() + kIdOffset, frame_size - kIdOffset - 1);
    if (expected != buffer_[frame_size - 1]) {
      ++checksum_errors_;
      drop(2);
      continue;
    }

    const Frame frame{
      buffer_[kIdOffset],
      buffer_[kCmdOffset],
      static_cast<uint16_t>(buffer_[kAddrOffset] | (buffer_[kAddrOffset + 1] << 8)),
      buffer_.data() + kDataOffset,
      len - kLenOverhead};
    ++frames_ok_;
    callback_(frame);

    std::memmove(buffer_.data(), buffer_.data() + frame_size, size_ - frame_size);
    size_ -= frame_size;
  }
}

}  // namespace inspire_hands_rh5dg2
