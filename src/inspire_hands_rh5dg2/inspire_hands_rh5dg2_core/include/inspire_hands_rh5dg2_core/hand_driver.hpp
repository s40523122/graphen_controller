#ifndef INSPIRE_HANDS_RH5DG2_CORE__HAND_DRIVER_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__HAND_DRIVER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "inspire_hands_rh5dg2_core/frame_parser.hpp"
#include "inspire_hands_rh5dg2_core/protocol.hpp"
#include "inspire_hands_rh5dg2_core/serial_port.hpp"

namespace inspire_hands_rh5dg2 {

struct DriverConfig {
  uint8_t hand_id{1};
  // 等待單一回應的上限。115200 baud 下狀態區塊的回應約 15 ms
  int response_timeout_ms{50};
  // 每幾圈讀一次觸覺區塊；0 表示不讀
  int tactile_every_n{10};
  // 每圈的最短週期；0 表示依匯流排速度盡快輪詢
  int min_cycle_ms{0};
};

struct HandState {
  StateBlock joints;
  TactileBlock tactile;
  bool has_tactile{false};
  uint64_t sequence{0};  // 每讀到一次狀態區塊加一
};

struct Stats {
  uint64_t requests{0};
  uint64_t responses_ok{0};
  uint64_t timeouts{0};
  uint64_t bad_responses{0};  // checksum 正確但 ID / 指令 / 位址 / 長度不符或寫入被拒
  uint64_t checksum_errors{0};
  uint64_t bytes_dropped{0};
  uint64_t io_errors{0};
  uint64_t commands_sent{0};
  double cycle_rate_hz{0.0};
};

// 一隻手的驅動。協議是請求-回應，所有 serial I/O 都在背景 thread（start() 之後）或
// 呼叫端 thread（start() 之前的同步 API）中進行，兩者不會同時存在。
//
// - set_command() / get_latest() 以 try_lock 交接，不阻塞、不配置記憶體（RT 安全）。
// - 背景 thread 每圈：有新指令時寫入目標角度 → 讀狀態區塊 → 每 tactile_every_n 圈讀觸覺區塊。
//   寫入失敗時指令保留，下一圈重送。
// - 所有錯誤以回傳值 / 統計表示，不丟例外。
class HandDriver {
public:
  static constexpr std::chrono::milliseconds kRateWindow{1000};

  explicit HandDriver(DriverConfig config = {});
  ~HandDriver();

  HandDriver(const HandDriver &) = delete;
  HandDriver & operator=(const HandDriver &) = delete;

  // 開啟 port；已開啟時會先關閉。失敗原因見 last_error()
  bool open(const std::string & port, int baudrate);
  // 停止背景 thread 並關閉 port
  void close();
  bool is_open() const {return port_.is_open();}
  const std::string & last_error() const {return last_error_;}
  const DriverConfig & config() const {return config_;}

  bool start();
  void stop();
  bool is_running() const {return running_.load();}

  // 同步 API：只能在背景 thread 未執行時呼叫（non-RT），否則回傳 false
  bool set_speed(int16_t speed);
  bool write_angles(const JointRaw & angles);
  bool read_state(StateBlock & out);
  bool read_tactile(TactileBlock & out);

  // RT 端：交出新的目標角度（硬體順序）；lock 正被背景 thread 持有時回傳 false，呼叫端下週期再送
  bool set_command(const JointRaw & angles);
  // RT 端：複製最新狀態；還沒有資料或 lock 正被持有時回傳 false
  bool get_latest(HandState & out) const;

  Stats get_stats() const;
  // 距離最後一次讀到狀態區塊的時間；還沒有時回傳 nullopt
  std::optional<double> ms_since_last_state() const;

private:
  enum class Expect { kRead, kWrite };

  void loop();
  void update_rate(std::chrono::steady_clock::time_point now);
  // 送出請求並等待符合的回應；成功時 response_data_ 內為回應的 data
  bool transact(const std::vector<uint8_t> & request, Expect expect, uint16_t address,
    size_t byte_len);
  bool do_write(uint16_t address, const std::vector<uint8_t> & data);
  bool do_read_state(StateBlock & out);
  bool do_read_tactile(TactileBlock & out);
  void on_frame(const Frame & f);

  DriverConfig config_;
  SerialPort port_;
  FrameParser parser_;
  std::string last_error_;

  // transact() 用的暫存（只在進行 I/O 的 thread 中使用）
  std::array<uint8_t, 512> read_buffer_{};
  Expect expect_{Expect::kRead};
  uint16_t expect_address_{0};
  size_t expect_len_{0};
  bool frame_ready_{false};
  std::vector<uint8_t> response_data_;
  std::vector<uint8_t> state_request_;
  std::vector<uint8_t> tactile_request_;

  std::thread thread_;
  std::atomic<bool> running_{false};
  // stop() 時設定，讓進行中的請求不必等到逾時
  std::atomic<bool> abort_{false};

  mutable std::mutex command_mutex_;
  JointRaw pending_command_{};
  uint64_t command_seq_{0};
  uint64_t sent_seq_{0};  // 只在背景 thread 中使用

  mutable std::mutex state_mutex_;
  HandState latest_;
  bool has_latest_{false};

  std::atomic<uint64_t> requests_{0};
  std::atomic<uint64_t> responses_ok_{0};
  std::atomic<uint64_t> timeouts_{0};
  std::atomic<uint64_t> bad_responses_{0};
  std::atomic<uint64_t> checksum_errors_{0};
  std::atomic<uint64_t> bytes_dropped_{0};
  std::atomic<uint64_t> io_errors_{0};
  std::atomic<uint64_t> commands_sent_{0};
  std::atomic<double> cycle_rate_hz_{0.0};
  std::atomic<int64_t> last_state_ns_{0};  // steady_clock，0 表示沒有資料

  std::chrono::steady_clock::time_point rate_window_start_{};
  uint64_t rate_window_count_{0};
};

}  // namespace inspire_hands_rh5dg2

#endif  // INSPIRE_HANDS_RH5DG2_CORE__HAND_DRIVER_HPP_
