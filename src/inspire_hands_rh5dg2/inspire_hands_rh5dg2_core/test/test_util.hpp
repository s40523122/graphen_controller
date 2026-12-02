#ifndef INSPIRE_HANDS_RH5DG2_CORE__TEST__TEST_UTIL_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__TEST__TEST_UTIL_HPP_

#include <cstdint>
#include <vector>

#include "inspire_hands_rh5dg2_core/protocol.hpp"

namespace test_util {

using Bytes = std::vector<uint8_t>;

// 組手 → 主機的回應幀（格式同請求，只有幀頭相反）
inline Bytes response(uint8_t id, uint8_t cmd, uint16_t address, const Bytes & data)
{
  namespace ih = inspire_hands_rh5dg2;
  Bytes f{ih::kResponseHeader0, ih::kResponseHeader1, id,
    static_cast<uint8_t>(data.size() + ih::kLenOverhead), cmd,
    static_cast<uint8_t>(address & 0xFF), static_cast<uint8_t>(address >> 8)};
  f.insert(f.end(), data.begin(), data.end());
  f.push_back(ih::checksum(f.data() + ih::kIdOffset, f.size() - ih::kIdOffset));
  return f;
}

inline Bytes write_ack(uint8_t id, uint16_t address, uint8_t result = 0x01)
{
  return response(id, inspire_hands_rh5dg2::kCmdWrite, address, {result});
}

// 暫存器 i 的值為 base + i（int16 little-endian）
inline Bytes register_data(size_t registers, int16_t base)
{
  Bytes d;
  for (size_t i = 0; i < registers; ++i) {
    const auto v = static_cast<uint16_t>(base + static_cast<int16_t>(i));
    d.push_back(static_cast<uint8_t>(v & 0xFF));
    d.push_back(static_cast<uint8_t>(v >> 8));
  }
  return d;
}

}  // namespace test_util

#endif  // INSPIRE_HANDS_RH5DG2_CORE__TEST__TEST_UTIL_HPP_
