#include "inspire_hands_rh5dg2_core/hand_driver.hpp"

#include <algorithm>
#include <utility>

namespace inspire_hands_rh5dg2 {

namespace {

// 單次 poll 的上限，讓 stop() 不必等到整個回應逾時
constexpr int kPollSliceMs = 20;

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

HandDriver::HandDriver(DriverConfig config)
: config_(config),
  parser_([this](const Frame & f) {on_frame(f);})
{
  response_data_.reserve(kMaxDataSize);
  state_request_ = build_read_request(
    config_.hand_id, reg::kStateBlock, static_cast<uint8_t>(kStateBlockBytes));
  tactile_request_ = build_read_request(
    config_.hand_id, reg::kTactileBlock, static_cast<uint8_t>(kTactileBlockBytes));
}

HandDriver::~HandDriver()
{
  close();
}

bool HandDriver::open(const std::string & port, int baudrate)
{
  close();
  if (config_.response_timeout_ms <= 0 || config_.tactile_every_n < 0 ||
    config_.min_cycle_ms < 0)
  {
    last_error_ = "invalid driver config";
    return false;
  }
  if (!port_.open(port, baudrate)) {
    last_error_ = port_.last_error();
    return false;
  }
  parser_.reset();
  last_error_.clear();
  return true;
}

void HandDriver::close()
{
  stop();
  port_.close();
}

bool HandDriver::start()
{
  if (running_) {
    return true;
  }
  if (!port_.is_open()) {
    last_error_ = "port is not open";
    return false;
  }
  rate_window_start_ = std::chrono::steady_clock::now();
  rate_window_count_ = 0;
  abort_ = false;
  running_ = true;
  thread_ = std::thread([this] {loop();});
  return true;
}

void HandDriver::stop()
{
  abort_ = true;
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
  abort_ = false;
}

// ── 同步 API ─────────────────────────────────────────────────

bool HandDriver::set_speed(int16_t speed)
{
  if (running_) {
    last_error_ = "set_speed() requires the driver to be stopped";
    return false;
  }
  JointRaw values;
  values.fill(speed);
  if (!do_write(reg::kSpeedSet, encode_joints(values))) {
    last_error_ = "set_speed: no valid response";
    return false;
  }
  return true;
}

bool HandDriver::write_angles(const JointRaw & angles)
{
  if (running_) {
    last_error_ = "write_angles() requires the driver to be stopped";
    return false;
  }
  if (!do_write(reg::kAngleSet, encode_joints(angles))) {
    last_error_ = "write_angles: no valid response";
    return false;
  }
  return true;
}

bool HandDriver::read_state(StateBlock & out)
{
  if (running_) {
    last_error_ = "read_state() requires the driver to be stopped";
    return false;
  }
  if (!do_read_state(out)) {
    last_error_ = "read_state: no valid response";
    return false;
  }
  return true;
}

bool HandDriver::read_tactile(TactileBlock & out)
{
  if (running_) {
    last_error_ = "read_tactile() requires the driver to be stopped";
    return false;
  }
  if (!do_read_tactile(out)) {
    last_error_ = "read_tactile: no valid response";
    return false;
  }
  return true;
}

// ── RT 交接 ──────────────────────────────────────────────────

bool HandDriver::set_command(const JointRaw & angles)
{
  std::unique_lock<std::mutex> lock(command_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    return false;
  }
  pending_command_ = angles;
  ++command_seq_;
  return true;
}

bool HandDriver::get_latest(HandState & out) const
{
  std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
  if (!lock.owns_lock() || !has_latest_) {
    return false;
  }
  out = latest_;
  return true;
}

Stats HandDriver::get_stats() const
{
  Stats s;
  s.requests = requests_.load();
  s.responses_ok = responses_ok_.load();
  s.timeouts = timeouts_.load();
  s.bad_responses = bad_responses_.load();
  s.checksum_errors = checksum_errors_.load();
  s.bytes_dropped = bytes_dropped_.load();
  s.io_errors = io_errors_.load();
  s.commands_sent = commands_sent_.load();
  s.cycle_rate_hz = cycle_rate_hz_.load();
  return s;
}

std::optional<double> HandDriver::ms_since_last_state() const
{
  const int64_t last = last_state_ns_.load();
  if (last == 0) {
    return std::nullopt;
  }
  return static_cast<double>(steady_now_ns() - last) / 1e6;
}

// ── 背景 thread ──────────────────────────────────────────────

void HandDriver::loop()
{
  uint64_t cycle = 0;
  StateBlock state;
  TactileBlock tactile;
  while (running_) {
    const auto cycle_start = std::chrono::steady_clock::now();

    // 1. 有新指令才寫入；失敗時保留，下一圈重送
    std::optional<std::pair<uint64_t, JointRaw>> command;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (command_seq_ != sent_seq_) {
        command.emplace(command_seq_, pending_command_);
      }
    }
    if (command && do_write(reg::kAngleSet, encode_joints(command->second))) {
      sent_seq_ = command->first;
      ++commands_sent_;
    }
    if (!running_) {
      break;
    }

    // 2. 狀態區塊
    if (do_read_state(state)) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_.joints = state;
      ++latest_.sequence;
      has_latest_ = true;
      last_state_ns_ = steady_now_ns();
    }

    // 3. 觸覺區塊（降頻）
    if (running_ && config_.tactile_every_n > 0 &&
      cycle % static_cast<uint64_t>(config_.tactile_every_n) == 0 &&
      do_read_tactile(tactile))
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_.tactile = tactile;
      latest_.has_tactile = true;
    }

    ++cycle;
    const auto now = std::chrono::steady_clock::now();
    update_rate(now);
    if (config_.min_cycle_ms > 0) {
      const auto next = cycle_start + std::chrono::milliseconds(config_.min_cycle_ms);
      // 分段睡眠，讓 stop() 及時生效
      while (running_ && std::chrono::steady_clock::now() < next) {
        std::this_thread::sleep_for(
          std::min<std::chrono::steady_clock::duration>(
            next - std::chrono::steady_clock::now(), std::chrono::milliseconds(kPollSliceMs)));
      }
    }
  }
}

void HandDriver::update_rate(std::chrono::steady_clock::time_point now)
{
  ++rate_window_count_;
  const auto elapsed = now - rate_window_start_;
  if (elapsed >= kRateWindow) {
    const double sec = std::chrono::duration<double>(elapsed).count();
    cycle_rate_hz_ = static_cast<double>(rate_window_count_) / sec;
    rate_window_count_ = 0;
    rate_window_start_ = now;
  }
}

// ── 請求-回應 ────────────────────────────────────────────────

bool HandDriver::do_write(uint16_t address, const std::vector<uint8_t> & data)
{
  const auto request = build_write_request(config_.hand_id, address, data.data(), data.size());
  return transact(request, Expect::kWrite, address, 1);
}

bool HandDriver::do_read_state(StateBlock & out)
{
  return transact(state_request_, Expect::kRead, reg::kStateBlock, kStateBlockBytes) &&
         decode_state_block(response_data_.data(), response_data_.size(), out);
}

bool HandDriver::do_read_tactile(TactileBlock & out)
{
  return transact(tactile_request_, Expect::kRead, reg::kTactileBlock, kTactileBlockBytes) &&
         decode_tactile_block(response_data_.data(), response_data_.size(), out);
}

void HandDriver::on_frame(const Frame & f)
{
  if (frame_ready_) {
    // 已經拿到這次請求的回應，其餘的幀不屬於這次請求
    ++bad_responses_;
    return;
  }
  const ResponseError err = expect_ == Expect::kRead ?
    check_read_response(f, config_.hand_id, expect_address_, expect_len_) :
    check_write_response(f, config_.hand_id, expect_address_);
  if (err != ResponseError::kNone) {
    ++bad_responses_;
    return;
  }
  response_data_.assign(f.data, f.data + f.data_len);
  frame_ready_ = true;
}

bool HandDriver::transact(
  const std::vector<uint8_t> & request, Expect expect, uint16_t address, size_t byte_len)
{
  if (request.empty() || !port_.is_open()) {
    return false;
  }
  expect_ = expect;
  expect_address_ = address;
  expect_len_ = byte_len;
  frame_ready_ = false;

  // 清掉前一次逾時後才到的回應，避免被當成這次的
  port_.flush_input();
  parser_.reset();

  ++requests_;
  if (!port_.write_all(request.data(), request.size())) {
    ++io_errors_;
    return false;
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.response_timeout_ms);
  bool ok = false;
  while (!abort_) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    if (remaining <= 0) {
      ++timeouts_;
      break;
    }
    const ssize_t n = port_.read(
      read_buffer_.data(), read_buffer_.size(),
      static_cast<int>(std::min<int64_t>(remaining, kPollSliceMs)));
    if (n < 0) {
      ++io_errors_;
      // 裝置斷線時 read 會立刻失敗，等一個 poll 時間再回去，避免空轉
      std::this_thread::sleep_for(
        std::chrono::milliseconds(std::min<int64_t>(remaining, kPollSliceMs)));
      continue;
    }
    if (n > 0) {
      parser_.feed(read_buffer_.data(), static_cast<size_t>(n));
      if (frame_ready_) {
        ok = true;
        break;
      }
    }
  }

  checksum_errors_ = parser_.checksum_errors();
  bytes_dropped_ = parser_.bytes_dropped();
  if (ok) {
    ++responses_ok_;
  }
  return ok;
}

}  // namespace inspire_hands_rh5dg2
