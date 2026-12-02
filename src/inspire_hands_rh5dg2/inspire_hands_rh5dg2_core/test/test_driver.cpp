#include <gtest/gtest.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "inspire_hands_rh5dg2_core/hand_driver.hpp"
#include "test_util.hpp"

namespace ih = inspire_hands_rh5dg2;
using test_util::Bytes;
using namespace std::chrono_literals;

namespace {

// 以 pty 模擬一隻手：master 端扮演裝置，HandDriver 開啟 slave 端。
// 依請求回應狀態區塊（角度 = 1000 + i）、觸覺區塊與寫入 ACK，並記錄收到的寫入。
class FakeHand {
public:
  explicit FakeHand(uint8_t id = 1)
  : id_(id)
  {
    char name[256] = {};
    if (openpty(&master_, &slave_, name, nullptr, nullptr) == 0) {
      slave_name_ = name;
    }
  }

  ~FakeHand()
  {
    stop();
    if (slave_ >= 0) {
      ::close(slave_);
    }
    if (master_ >= 0) {
      ::close(master_);
    }
  }

  bool ok() const {return !slave_name_.empty();}
  const std::string & slave_name() const {return slave_name_;}

  void start()
  {
    running_ = true;
    thread_ = std::thread([this] {loop();});
  }

  void stop()
  {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  std::atomic<bool> respond{true};
  std::atomic<bool> corrupt{false};     // 回應的 checksum 錯誤
  std::atomic<bool> wrong_id{false};    // 以別的 ID 回應
  std::atomic<bool> noise{false};       // 回應前加雜訊
  std::atomic<int> state_reads{0};
  std::atomic<int> tactile_reads{0};

  std::vector<Bytes> angle_writes()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return angle_writes_;
  }
  std::vector<Bytes> speed_writes()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return speed_writes_;
  }

private:
  void write_bytes(Bytes b)
  {
    if (corrupt) {
      b.back() ^= 0xFF;
    }
    if (noise) {
      b.insert(b.begin(), {0x00, 0x90, 0x55});
    }
    size_t off = 0;
    while (off < b.size()) {
      const ssize_t n = ::write(master_, b.data() + off, b.size() - off);
      if (n <= 0) {
        return;
      }
      off += static_cast<size_t>(n);
    }
  }

  void handle(const Bytes & req)
  {
    const uint8_t cmd = req[ih::kCmdOffset];
    const auto addr = static_cast<uint16_t>(req[ih::kAddrOffset] | (req[ih::kAddrOffset + 1] << 8));
    const Bytes data(req.begin() + ih::kDataOffset, req.end() - 1);
    if (cmd == ih::kCmdWrite) {
      std::lock_guard<std::mutex> lock(mutex_);
      (addr == ih::reg::kAngleSet ? angle_writes_ : speed_writes_).push_back(data);
    } else if (addr == ih::reg::kStateBlock) {
      ++state_reads;
    } else if (addr == ih::reg::kTactileBlock) {
      ++tactile_reads;
    }
    if (!respond) {
      return;
    }
    const uint8_t id = wrong_id ? static_cast<uint8_t>(id_ + 1) : id_;
    if (cmd == ih::kCmdWrite) {
      write_bytes(test_util::write_ack(id, addr));
    } else if (addr == ih::reg::kStateBlock) {
      write_bytes(test_util::response(
          id, cmd, addr, test_util::register_data(ih::reg::kStateBlockRegisters, 1000)));
    } else if (addr == ih::reg::kTactileBlock) {
      write_bytes(test_util::response(
          id, cmd, addr, test_util::register_data(ih::reg::kTactileBlockRegisters, 0)));
    }
  }

  void loop()
  {
    Bytes pending;
    while (running_) {
      pollfd pfd{master_, POLLIN, 0};
      if (::poll(&pfd, 1, 1) > 0 && (pfd.revents & POLLIN)) {
        uint8_t buf[512];
        const ssize_t n = ::read(master_, buf, sizeof(buf));
        if (n > 0) {
          pending.insert(pending.end(), buf, buf + n);
        }
      }
      // 請求幀：EB 90 id len ... checksum
      while (pending.size() >= ih::kHeaderSize) {
        if (pending[0] != ih::kRequestHeader0 || pending[1] != ih::kRequestHeader1) {
          pending.erase(pending.begin());
          continue;
        }
        const size_t size = ih::kHeaderSize + pending[ih::kLenOffset] + ih::kChecksumSize;
        if (pending.size() < size) {
          break;
        }
        handle(Bytes(pending.begin(), pending.begin() + size));
        pending.erase(pending.begin(), pending.begin() + size);
      }
    }
  }

  uint8_t id_;
  int master_{-1};
  int slave_{-1};
  std::string slave_name_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::mutex mutex_;
  std::vector<Bytes> angle_writes_;
  std::vector<Bytes> speed_writes_;
};

class DriverTest : public ::testing::Test {
protected:
  void SetUp() override
  {
    ASSERT_TRUE(hand.ok());
    hand.start();
  }

  ih::DriverConfig config(int tactile_every_n = 2)
  {
    ih::DriverConfig c;
    c.hand_id = 1;
    c.response_timeout_ms = 30;
    c.tactile_every_n = tactile_every_n;
    return c;
  }

  // 等待條件成立（最多 timeout）
  template<typename Pred>
  bool wait_for(Pred pred, std::chrono::milliseconds timeout = 1000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (pred()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return pred();
  }

  FakeHand hand;
};

}  // namespace

TEST_F(DriverTest, SyncReadState)
{
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200)) << driver.last_error();
  ih::StateBlock s;
  ASSERT_TRUE(driver.read_state(s)) << driver.last_error();
  EXPECT_EQ(s.angle[0], 1000);
  EXPECT_EQ(s.temperature[12], 1000 + 70 + 12);
}

TEST_F(DriverTest, SyncSetSpeed)
{
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.set_speed(800));
  const auto writes = hand.speed_writes();
  ASSERT_EQ(writes.size(), 1u);
  ASSERT_EQ(writes[0].size(), 26u);
  EXPECT_EQ(writes[0][0], 0x20);  // 800 = 0x0320
  EXPECT_EQ(writes[0][1], 0x03);
}

TEST_F(DriverTest, SyncApiRejectedWhileRunning)
{
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.start());
  EXPECT_FALSE(driver.set_speed(800));
  driver.stop();
  EXPECT_TRUE(driver.set_speed(800));
}

TEST_F(DriverTest, BackgroundPolling)
{
  ih::HandDriver driver(config(2));
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.start());
  ih::HandState state;
  ASSERT_TRUE(wait_for([&] {return driver.get_latest(state) && state.has_tactile;}));
  EXPECT_EQ(state.joints.angle[3], 1003);
  EXPECT_EQ(state.tactile.normal[5], 25);
  ASSERT_TRUE(wait_for([&] {return hand.state_reads >= 10;}));
  // 觸覺每 2 圈讀一次
  EXPECT_LE(hand.tactile_reads.load(), hand.state_reads.load() / 2 + 1);
  EXPECT_TRUE(driver.ms_since_last_state().has_value());
}

TEST_F(DriverTest, CommandSentOnlyWhenChanged)
{
  ih::HandDriver driver(config(0));
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.start());
  ih::JointRaw cmd{};
  cmd[0] = 1234;
  ASSERT_TRUE(wait_for([&] {return driver.set_command(cmd);}));
  ASSERT_TRUE(wait_for([&] {return hand.angle_writes().size() == 1;}));
  // 沒有新指令時不重送
  const int reads = hand.state_reads;
  ASSERT_TRUE(wait_for([&] {return hand.state_reads >= reads + 5;}));
  EXPECT_EQ(hand.angle_writes().size(), 1u);
  const auto w = hand.angle_writes()[0];
  EXPECT_EQ(w[0], 1234 & 0xFF);
  EXPECT_EQ(w[1], 1234 >> 8);
  EXPECT_EQ(driver.get_stats().commands_sent, 1u);
}

TEST_F(DriverTest, NoResponseDoesNotBlockConsumer)
{
  hand.respond = false;
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.start());
  ASSERT_TRUE(wait_for([&] {return driver.get_stats().timeouts >= 3;}));
  // RT 端呼叫立刻回傳
  ih::HandState state;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 1000; ++i) {
    EXPECT_FALSE(driver.get_latest(state));
    driver.set_command(ih::JointRaw{});
  }
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 20ms);
  EXPECT_FALSE(driver.ms_since_last_state().has_value());

  // 恢復回應後重新取得資料，未送出的指令也會補送
  hand.respond = true;
  ASSERT_TRUE(wait_for([&] {return driver.get_latest(state);}));
  ASSERT_TRUE(wait_for([&] {return !hand.angle_writes().empty();}));
}

TEST_F(DriverTest, CorruptResponsesRejected)
{
  hand.corrupt = true;
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ih::StateBlock s;
  EXPECT_FALSE(driver.read_state(s));
  EXPECT_GE(driver.get_stats().checksum_errors, 1u);
  EXPECT_EQ(driver.get_stats().timeouts, 1u);
}

TEST_F(DriverTest, WrongIdRejected)
{
  hand.wrong_id = true;
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ih::StateBlock s;
  EXPECT_FALSE(driver.read_state(s));
  EXPECT_EQ(driver.get_stats().bad_responses, 1u);
}

TEST_F(DriverTest, NoiseBeforeResponseTolerated)
{
  hand.noise = true;
  ih::HandDriver driver(config());
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ih::StateBlock s;
  EXPECT_TRUE(driver.read_state(s));
  EXPECT_GE(driver.get_stats().bytes_dropped, 3u);
}

TEST_F(DriverTest, StopIsFast)
{
  hand.respond = false;
  ih::DriverConfig c = config();
  c.response_timeout_ms = 500;
  ih::HandDriver driver(c);
  ASSERT_TRUE(driver.open(hand.slave_name(), 115200));
  ASSERT_TRUE(driver.start());
  std::this_thread::sleep_for(50ms);
  const auto t0 = std::chrono::steady_clock::now();
  driver.stop();
  // 進行中的請求會被中斷，不必等到 500 ms 逾時
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 100ms);
}

TEST(DriverStandalone, OpenRejectsBadBaudrate)
{
  ih::HandDriver driver;
  EXPECT_FALSE(driver.open("/dev/null", 12345));
  EXPECT_FALSE(driver.last_error().empty());
}

TEST(DriverStandalone, StartRequiresOpen)
{
  ih::HandDriver driver;
  EXPECT_FALSE(driver.start());
}
