#ifndef INSPIRE_HANDS_RH5DG2_CORE__PROTOCOL_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace inspire_hands_rh5dg2 {

// RS485 暫存器協議（請求-回應，一次只能有一個請求在等待）。
//
// 請求：EB 90 | id | len | cmd | addr_l | addr_h | data... | checksum
// 回應：90 EB | id | len | cmd | addr_l | addr_h | data... | checksum
//   - len = cmd + 位址 2 bytes + data 的長度（= data 長度 + 3）
//   - checksum = 幀頭之後到 checksum 之前（id 起）所有 byte 和的低 8 bits
//   - 讀取請求的 data 為 1 byte：要讀的 byte 數；回應的 data 為暫存器內容（int16 little-endian）
//   - 寫入回應的 data 為 1 byte：kWriteOk 表示成功
// 協議另有 Python 實作（dexterous_hand_hardware/scripts/hand_serial_test.py），改動時要同步。

constexpr uint8_t kRequestHeader0 = 0xEB;
constexpr uint8_t kRequestHeader1 = 0x90;
constexpr uint8_t kResponseHeader0 = 0x90;
constexpr uint8_t kResponseHeader1 = 0xEB;

constexpr uint8_t kCmdRead = 0x11;
constexpr uint8_t kCmdWrite = 0x12;
constexpr uint8_t kWriteOk = 0x01;

// 幀頭 2 + id 1 + len 1；cmd 與位址算在 len 內
constexpr size_t kHeaderSize = 4;
constexpr size_t kIdOffset = 2;
constexpr size_t kLenOffset = 3;
constexpr size_t kCmdOffset = 4;
constexpr size_t kAddrOffset = 5;
constexpr size_t kDataOffset = 7;
constexpr size_t kLenOverhead = 3;  // len 中 cmd + 位址的部分
constexpr size_t kChecksumSize = 1;
// len 欄位為 1 byte
constexpr size_t kMaxDataSize = 255 - kLenOverhead;
constexpr size_t kMaxFrameSize = kDataOffset + kMaxDataSize + kChecksumSize;

constexpr size_t kNumJoints = 13;
constexpr size_t kNumTactile = 8;

namespace reg {
constexpr uint16_t kAngleSet = 0x0438;  // 13 × int16，目標角度（原始值）
constexpr uint16_t kSpeedSet = 0x0454;  // 13 × int16，速度

// 狀態區塊：6 個欄位，各 kStateFieldStride 個暫存器（前 13 個有效）
constexpr uint16_t kStateBlock = 1136;  // 0x0470，第一個欄位即實際角度
constexpr size_t kStateFieldStride = 14;
constexpr size_t kStateNumFields = 6;
constexpr size_t kStateBlockRegisters = 83;  // 最後一個欄位只需要 13 個暫存器

// 觸覺區塊：5 根手指各 kTactileFingerStride 個暫存器，之後 3 個掌心區域各 kTactilePalmStride 個
constexpr uint16_t kTactileBlock = 3000;
constexpr size_t kTactileFingers = 5;
constexpr size_t kTactileFingerStride = 5;
constexpr size_t kTactilePalms = 3;
constexpr size_t kTactilePalmStride = 3;
constexpr size_t kTactileBlockRegisters =
  kTactileFingers * kTactileFingerStride + kTactilePalms * kTactilePalmStride;
}  // namespace reg

// 狀態區塊的欄位順序
enum class StateField : size_t {
  kAngle = 0,        // 實際角度（原始值）
  kForce = 1,        // g
  kCurrent = 2,      // mA
  kError = 3,        // 錯誤碼
  kStatus = 4,       // 狀態碼
  kTemperature = 5,  // °C
};

// 以硬體順序排列的 13 軸原始值
using JointRaw = std::array<int16_t, kNumJoints>;

struct StateBlock {
  JointRaw angle{};
  JointRaw force{};
  JointRaw current{};
  JointRaw error{};
  JointRaw status{};
  JointRaw temperature{};
};

// 8 個區域：0–4 手指（依暫存器順序），5–7 掌心
struct TactileBlock {
  std::array<uint16_t, kNumTactile> normal{};     // 0.01 N
  std::array<uint16_t, kNumTactile> tangent{};    // 0.01 N
  std::array<uint16_t, kNumTactile> direction{};  // 原始值
};

enum class ResponseError {
  kNone,
  kIdMismatch,     // 不是這隻手的回應
  kCommand,        // 指令碼不符
  kAddress,        // 位址不符
  kLength,         // 資料長度不符
  kWriteRejected,  // 寫入回應不是 kWriteOk
};

const char * to_string(ResponseError e);

// 解析器交出的回應幀（checksum 已驗證）；data 指標只在 callback 期間有效
struct Frame {
  uint8_t id;
  uint8_t cmd;
  uint16_t address;
  const uint8_t * data;
  size_t data_len;
};

uint8_t checksum(const uint8_t * data, size_t len);

// 組請求幀；data 超過 kMaxDataSize 時回傳空 vector
std::vector<uint8_t> build_write_request(
  uint8_t id, uint16_t address, const uint8_t * data, size_t len);
std::vector<uint8_t> build_read_request(uint8_t id, uint16_t address, uint8_t byte_len);

// 13 軸 int16 → little-endian bytes
std::vector<uint8_t> encode_joints(const JointRaw & values);

// 驗證回應是否對應某個請求
ResponseError check_read_response(
  const Frame & f, uint8_t id, uint16_t address, size_t byte_len);
ResponseError check_write_response(const Frame & f, uint8_t id, uint16_t address);

// 解碼區塊；長度不符時回傳 false
bool decode_state_block(const uint8_t * data, size_t len, StateBlock & out);
bool decode_tactile_block(const uint8_t * data, size_t len, TactileBlock & out);

constexpr size_t kStateBlockBytes = reg::kStateBlockRegisters * 2;
constexpr size_t kTactileBlockBytes = reg::kTactileBlockRegisters * 2;

bool is_supported_baudrate(int baudrate);

}  // namespace inspire_hands_rh5dg2

#endif  // INSPIRE_HANDS_RH5DG2_CORE__PROTOCOL_HPP_
