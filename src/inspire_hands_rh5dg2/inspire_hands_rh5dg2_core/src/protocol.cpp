#include "inspire_hands_rh5dg2_core/protocol.hpp"

#include <algorithm>

namespace inspire_hands_rh5dg2 {

namespace {

constexpr std::array<int, 6> kSupportedBaudrates{19200, 38400, 57600, 115200, 230400, 460800};

std::vector<uint8_t> build_request(
  uint8_t id, uint8_t cmd, uint16_t address, const uint8_t * data, size_t len)
{
  if (len > kMaxDataSize) {
    return {};
  }
  std::vector<uint8_t> frame;
  frame.reserve(kDataOffset + len + kChecksumSize);
  frame.push_back(kRequestHeader0);
  frame.push_back(kRequestHeader1);
  frame.push_back(id);
  frame.push_back(static_cast<uint8_t>(len + kLenOverhead));
  frame.push_back(cmd);
  frame.push_back(static_cast<uint8_t>(address & 0xFF));
  frame.push_back(static_cast<uint8_t>((address >> 8) & 0xFF));
  frame.insert(frame.end(), data, data + len);
  frame.push_back(checksum(frame.data() + kIdOffset, frame.size() - kIdOffset));
  return frame;
}

int16_t read_i16_le(const uint8_t * p)
{
  return static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8)));
}

uint16_t read_u16_le(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

}  // namespace

const char * to_string(ResponseError e)
{
  switch (e) {
    case ResponseError::kNone:
      return "ok";
    case ResponseError::kIdMismatch:
      return "id mismatch";
    case ResponseError::kCommand:
      return "unexpected command";
    case ResponseError::kAddress:
      return "unexpected address";
    case ResponseError::kLength:
      return "unexpected length";
    case ResponseError::kWriteRejected:
      return "write rejected";
  }
  return "unknown";
}

uint8_t checksum(const uint8_t * data, size_t len)
{
  uint32_t sum = 0;
  for (size_t i = 0; i < len; ++i) {
    sum += data[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

std::vector<uint8_t> build_write_request(
  uint8_t id, uint16_t address, const uint8_t * data, size_t len)
{
  return build_request(id, kCmdWrite, address, data, len);
}

std::vector<uint8_t> build_read_request(uint8_t id, uint16_t address, uint8_t byte_len)
{
  return build_request(id, kCmdRead, address, &byte_len, 1);
}

std::vector<uint8_t> encode_joints(const JointRaw & values)
{
  std::vector<uint8_t> out;
  out.reserve(values.size() * 2);
  for (const auto v : values) {
    const auto u = static_cast<uint16_t>(v);
    out.push_back(static_cast<uint8_t>(u & 0xFF));
    out.push_back(static_cast<uint8_t>((u >> 8) & 0xFF));
  }
  return out;
}

ResponseError check_read_response(
  const Frame & f, uint8_t id, uint16_t address, size_t byte_len)
{
  if (f.id != id) {
    return ResponseError::kIdMismatch;
  }
  if (f.cmd != kCmdRead) {
    return ResponseError::kCommand;
  }
  if (f.address != address) {
    return ResponseError::kAddress;
  }
  if (f.data_len != byte_len) {
    return ResponseError::kLength;
  }
  return ResponseError::kNone;
}

ResponseError check_write_response(const Frame & f, uint8_t id, uint16_t address)
{
  if (f.id != id) {
    return ResponseError::kIdMismatch;
  }
  if (f.cmd != kCmdWrite) {
    return ResponseError::kCommand;
  }
  if (f.address != address) {
    return ResponseError::kAddress;
  }
  if (f.data_len != 1) {
    return ResponseError::kLength;
  }
  if (f.data[0] != kWriteOk) {
    return ResponseError::kWriteRejected;
  }
  return ResponseError::kNone;
}

bool decode_state_block(const uint8_t * data, size_t len, StateBlock & out)
{
  if (len != kStateBlockBytes) {
    return false;
  }
  const std::array<JointRaw *, reg::kStateNumFields> fields{
    &out.angle, &out.force, &out.current, &out.error, &out.status, &out.temperature};
  for (size_t f = 0; f < fields.size(); ++f) {
    for (size_t j = 0; j < kNumJoints; ++j) {
      const size_t reg_index = f * reg::kStateFieldStride + j;
      (*fields[f])[j] = read_i16_le(data + reg_index * 2);
    }
  }
  return true;
}

bool decode_tactile_block(const uint8_t * data, size_t len, TactileBlock & out)
{
  if (len != kTactileBlockBytes) {
    return false;
  }
  // 每個區域的前三個暫存器依序為 normal / tangent / direction；手指區域其餘兩個暫存器不使用
  auto fill = [&](size_t area, size_t first_reg) {
      out.normal[area] = read_u16_le(data + (first_reg + 0) * 2);
      out.tangent[area] = read_u16_le(data + (first_reg + 1) * 2);
      out.direction[area] = read_u16_le(data + (first_reg + 2) * 2);
    };
  for (size_t i = 0; i < reg::kTactileFingers; ++i) {
    fill(i, i * reg::kTactileFingerStride);
  }
  constexpr size_t kPalmStart = reg::kTactileFingers * reg::kTactileFingerStride;
  for (size_t i = 0; i < reg::kTactilePalms; ++i) {
    fill(reg::kTactileFingers + i, kPalmStart + i * reg::kTactilePalmStride);
  }
  return true;
}

bool is_supported_baudrate(int baudrate)
{
  return std::find(kSupportedBaudrates.begin(), kSupportedBaudrates.end(), baudrate) !=
         kSupportedBaudrates.end();
}

}  // namespace inspire_hands_rh5dg2
