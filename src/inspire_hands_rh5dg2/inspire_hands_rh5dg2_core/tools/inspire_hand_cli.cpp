// 不經 ROS 直接檢查一隻手的 RS485 通訊。
//
//   inspire_hand_cli [--port P] [--baud B] [--id N] [--timeout MS] state
//   inspire_hand_cli ... monitor [秒數]        背景輪詢，每秒印出頻率與錯誤統計
//   inspire_hand_cli ... speed <值>            13 軸設定相同速度（會改變手的狀態）
//   inspire_hand_cli ... angles <13 個原始值>  單次寫入目標角度（硬體順序，手會動）
//
// 手勢、互動介面見 dexterous_hand_hardware 的 hand_serial_test.py。

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "inspire_hands_rh5dg2_core/hand_driver.hpp"

namespace ih = inspire_hands_rh5dg2;

namespace {

void usage()
{
  std::fprintf(
    stderr,
    "usage: inspire_hand_cli [--port P] [--baud B] [--id N] [--timeout MS] <command>\n"
    "  state                 read joint state and tactile once\n"
    "  monitor [seconds]     poll in background and print stats every second (default 10)\n"
    "  speed <value>         set the same speed on all 13 joints\n"
    "  angles <13 raw>       write target angles once (hardware order; the hand moves)\n"
    "defaults: --port /dev/ttyUSB0 --baud 115200 --id 1 --timeout 50\n");
}

void print_row(const char * label, const ih::JointRaw & v)
{
  std::printf("%-12s", label);
  for (const auto x : v) {
    std::printf(" %6d", x);
  }
  std::printf("\n");
}

void print_state(const ih::StateBlock & s)
{
  print_row("angle", s.angle);
  print_row("force[g]", s.force);
  print_row("current[mA]", s.current);
  print_row("error", s.error);
  print_row("status", s.status);
  print_row("temp[C]", s.temperature);
}

void print_tactile(const ih::TactileBlock & t)
{
  std::printf("%-12s", "tactile");
  for (size_t i = 0; i < ih::kNumTactile; ++i) {
    std::printf(" [%zu] n=%u t=%u d=%u", i, t.normal[i], t.tangent[i], t.direction[i]);
  }
  std::printf("\n");
}

void print_stats(const ih::Stats & s, std::optional<double> age_ms)
{
  std::printf(
    "rate %.1f Hz | req %lu ok %lu timeout %lu bad %lu checksum %lu dropped %lu io %lu "
    "cmd %lu | last state %s\n",
    s.cycle_rate_hz, static_cast<unsigned long>(s.requests),
    static_cast<unsigned long>(s.responses_ok), static_cast<unsigned long>(s.timeouts),
    static_cast<unsigned long>(s.bad_responses), static_cast<unsigned long>(s.checksum_errors),
    static_cast<unsigned long>(s.bytes_dropped), static_cast<unsigned long>(s.io_errors),
    static_cast<unsigned long>(s.commands_sent),
    age_ms ? (std::to_string(static_cast<int>(*age_ms)) + " ms ago").c_str() : "never");
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string port = "/dev/ttyUSB0";
  int baud = 115200;
  ih::DriverConfig config;
  std::vector<std::string> args;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> const char * {
        if (i + 1 >= argc) {
          usage();
          std::exit(2);
        }
        return argv[++i];
      };
    if (a == "--port") {
      port = next();
    } else if (a == "--baud") {
      baud = std::atoi(next());
    } else if (a == "--id") {
      config.hand_id = static_cast<uint8_t>(std::atoi(next()));
    } else if (a == "--timeout") {
      config.response_timeout_ms = std::atoi(next());
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else {
      args.push_back(a);
    }
  }
  if (args.empty()) {
    usage();
    return 2;
  }

  ih::HandDriver driver(config);
  if (!driver.open(port, baud)) {
    std::fprintf(stderr, "open failed: %s\n", driver.last_error().c_str());
    return 1;
  }

  const std::string & cmd = args[0];
  if (cmd == "state") {
    ih::StateBlock state;
    if (!driver.read_state(state)) {
      std::fprintf(stderr, "%s\n", driver.last_error().c_str());
      print_stats(driver.get_stats(), std::nullopt);
      return 1;
    }
    print_state(state);
    ih::TactileBlock tactile;
    if (driver.read_tactile(tactile)) {
      print_tactile(tactile);
    } else {
      std::fprintf(stderr, "%s\n", driver.last_error().c_str());
    }
    return 0;
  }

  if (cmd == "monitor") {
    const int seconds = args.size() > 1 ? std::atoi(args[1].c_str()) : 10;
    if (!driver.start()) {
      std::fprintf(stderr, "%s\n", driver.last_error().c_str());
      return 1;
    }
    for (int i = 0; i < seconds; ++i) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      print_stats(driver.get_stats(), driver.ms_since_last_state());
    }
    driver.stop();
    ih::HandState state;
    // stop() 後 lock 不會被佔用
    if (driver.get_latest(state)) {
      print_state(state.joints);
    }
    return 0;
  }

  if (cmd == "speed" && args.size() == 2) {
    if (!driver.set_speed(static_cast<int16_t>(std::atoi(args[1].c_str())))) {
      std::fprintf(stderr, "%s\n", driver.last_error().c_str());
      return 1;
    }
    std::printf("ok\n");
    return 0;
  }

  if (cmd == "angles" && args.size() == 1 + ih::kNumJoints) {
    ih::JointRaw angles;
    for (size_t i = 0; i < ih::kNumJoints; ++i) {
      angles[i] = static_cast<int16_t>(std::atoi(args[1 + i].c_str()));
    }
    if (!driver.write_angles(angles)) {
      std::fprintf(stderr, "%s\n", driver.last_error().c_str());
      return 1;
    }
    std::printf("ok\n");
    return 0;
  }

  usage();
  return 2;
}
