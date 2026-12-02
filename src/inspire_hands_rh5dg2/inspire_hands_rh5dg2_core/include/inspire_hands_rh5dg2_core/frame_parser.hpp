#ifndef INSPIRE_HANDS_RH5DG2_CORE__FRAME_PARSER_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__FRAME_PARSER_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "inspire_hands_rh5dg2_core/protocol.hpp"

namespace inspire_hands_rh5dg2 {

// 串流式解析器：從任意切段的 byte 串流中找出手 → 主機的回應幀，checksum 正確才交出。
//
// - 幀頭之前的雜訊 byte 丟棄並計數；len 欄位不合理或 checksum 錯誤時跳過幀頭重新同步，
//   讓錯誤幀內部可能存在的真正幀頭有機會被找到。
// - 內部 buffer 在建構時配置一次，feed() 不配置記憶體。
// - callback 內不可再呼叫 feed()；非 thread-safe，由單一 thread 使用。
class FrameParser {
public:
  using FrameCallback = std::function<void (const Frame &)>;

  explicit FrameParser(FrameCallback callback);

  void feed(const uint8_t * data, size_t len);

  // 丟棄尚未解析完成的資料（例如送出新請求前）；統計值不變
  void reset() {size_ = 0;}

  uint64_t frames_ok() const {return frames_ok_;}
  uint64_t checksum_errors() const {return checksum_errors_;}
  uint64_t bytes_dropped() const {return bytes_dropped_;}

private:
  void process();
  void drop(size_t n);

  FrameCallback callback_;
  std::vector<uint8_t> buffer_;  // 容量 = 最長一幀
  size_t size_{0};

  uint64_t frames_ok_{0};
  uint64_t checksum_errors_{0};
  uint64_t bytes_dropped_{0};
};

}  // namespace inspire_hands_rh5dg2

#endif  // INSPIRE_HANDS_RH5DG2_CORE__FRAME_PARSER_HPP_
