#include "inspire_hands_rh5dg2_hardware/inspire_hand_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <unordered_map>

#include "rclcpp/logging.hpp"

namespace inspire_hands_rh5dg2_hardware {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace ih = inspire_hands_rh5dg2;

namespace {

constexpr double kStandardGravity = 9.80665;  // m/s² per g
constexpr double kGramToNewton = kStandardGravity / 1000.0;
constexpr double kMilliToUnit = 1e-3;
constexpr double kTactileToNewton = 0.01;  // 觸覺力的單位為 0.01 N
constexpr int kWarnThrottleMs = 2000;
constexpr auto kActivatePollPeriod = std::chrono::milliseconds(10);

enum JointState : size_t {
  kPosition = 0, kVelocity, kEffort, kCurrent, kError, kStatus, kTemperature,
};

using ParamMap = std::unordered_map<std::string, std::string>;

std::string get_param(const ParamMap & params, const std::string & key, const std::string & fallback)
{
  const auto it = params.find(key);
  return it == params.end() ? fallback : it->second;
}

bool parse_bool(const std::string & s, bool & out)
{
  if (s == "true" || s == "True" || s == "1") {
    out = true;
    return true;
  }
  if (s == "false" || s == "False" || s == "0") {
    out = false;
    return true;
  }
  return false;
}

// 必填的數值參數；缺少或格式錯誤時回傳 false
template<typename T>
bool parse_number(const ParamMap & params, const std::string & key, T & out)
{
  const auto it = params.find(key);
  if (it == params.end()) {
    return false;
  }
  try {
    size_t pos = 0;
    if constexpr (std::is_integral_v<T>) {
      out = static_cast<T>(std::stol(it->second, &pos));
    } else {
      out = static_cast<T>(std::stod(it->second, &pos));
    }
    return pos == it->second.size();
  } catch (const std::exception &) {
    return false;
  }
}

// 選填的數值參數：沒寫時保留 out 原值
template<typename T>
bool parse_optional(const ParamMap & params, const std::string & key, T & out)
{
  return params.find(key) == params.end() || parse_number(params, key, out);
}

}  // namespace

// ── 初始化與參數 ─────────────────────────────────────────────

CallbackReturn InspireHandSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("InspireHandSystem." + info_.name);
  if (!read_hardware_parameters() || !read_joints() || !read_sensors()) {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool InspireHandSystem::read_hardware_parameters()
{
  const auto & params = info_.hardware_parameters;

  port_ = get_param(params, "serial_port", "");
  if (port_.empty()) {
    RCLCPP_ERROR(logger_, "Parameter 'serial_port' is required");
    return false;
  }

  int hand_id = driver_config_.hand_id;
  if (!parse_optional(params, "hand_id", hand_id) ||
    !parse_optional(params, "baudrate", baudrate_) ||
    !parse_optional(params, "speed", speed_) ||
    !parse_optional(params, "response_timeout_ms", driver_config_.response_timeout_ms) ||
    !parse_optional(params, "tactile_every_n", driver_config_.tactile_every_n) ||
    !parse_optional(params, "min_cycle_ms", driver_config_.min_cycle_ms) ||
    !parse_optional(params, "data_timeout_ms", data_timeout_ms_) ||
    !parse_optional(params, "activate_timeout_ms", activate_timeout_ms_) ||
    !parse_optional(params, "command_deadband_raw", command_deadband_raw_) ||
    !parse_optional(params, "max_jump_raw", max_jump_raw_))
  {
    RCLCPP_ERROR(logger_, "Invalid numeric hardware parameter");
    return false;
  }
  if (!parse_bool(get_param(params, "error_on_timeout", "false"), error_on_timeout_)) {
    RCLCPP_ERROR(logger_, "Parameter 'error_on_timeout' must be true or false");
    return false;
  }

  if (hand_id < 1 || hand_id > 254) {
    RCLCPP_ERROR(logger_, "Parameter 'hand_id' must be in [1, 254], got %d", hand_id);
    return false;
  }
  driver_config_.hand_id = static_cast<uint8_t>(hand_id);
  if (!ih::is_supported_baudrate(baudrate_)) {
    RCLCPP_ERROR(logger_, "Unsupported baudrate %d", baudrate_);
    return false;
  }
  if (speed_ < 0 || speed_ > std::numeric_limits<int16_t>::max()) {
    RCLCPP_ERROR(logger_, "Parameter 'speed' must be in [0, 32767]");
    return false;
  }
  if (driver_config_.response_timeout_ms <= 0 || driver_config_.tactile_every_n < 0 ||
    driver_config_.min_cycle_ms < 0)
  {
    RCLCPP_ERROR(
      logger_,
      "'response_timeout_ms' must be > 0, 'tactile_every_n' and 'min_cycle_ms' must be >= 0");
    return false;
  }
  if (data_timeout_ms_ <= 0.0 || activate_timeout_ms_ <= 0) {
    RCLCPP_ERROR(logger_, "'data_timeout_ms' and 'activate_timeout_ms' must be > 0");
    return false;
  }
  if (command_deadband_raw_ < 0 || max_jump_raw_ < 0) {
    RCLCPP_ERROR(logger_, "'command_deadband_raw' and 'max_jump_raw' must be >= 0");
    return false;
  }
  return true;
}

bool InspireHandSystem::read_joints()
{
  if (info_.joints.size() != ih::kNumJoints) {
    RCLCPP_ERROR(
      logger_, "Expected %zu joints, got %zu", ih::kNumJoints, info_.joints.size());
    return false;
  }

  std::array<bool, ih::kNumJoints> used{};
  joints_.clear();
  joints_.reserve(info_.joints.size());
  for (const auto & info : info_.joints) {
    Joint j;
    j.name = info.name;
    const auto & p = info.parameters;

    int hw_index = -1;
    int raw_offset = 0;
    if (!parse_number(p, "hw_index", hw_index) ||
      !parse_number(p, "raw_0", j.calibration.raw_0) ||
      !parse_number(p, "rad_0", j.calibration.rad_0) ||
      !parse_number(p, "raw_1", j.calibration.raw_1) ||
      !parse_number(p, "rad_1", j.calibration.rad_1) ||
      !parse_optional(p, "raw_offset", raw_offset))
    {
      RCLCPP_ERROR(
        logger_,
        "Joint '%s': parameters hw_index, raw_0, rad_0, raw_1, rad_1 are required "
        "(raw_offset optional)", j.name.c_str());
      return false;
    }
    if (hw_index < 0 || hw_index >= static_cast<int>(ih::kNumJoints) || used[hw_index]) {
      RCLCPP_ERROR(
        logger_, "Joint '%s': hw_index %d is out of range or duplicated", j.name.c_str(),
        hw_index);
      return false;
    }
    used[hw_index] = true;
    j.hw_index = static_cast<size_t>(hw_index);
    j.calibration.raw_offset = raw_offset;
    if (!j.calibration.valid()) {
      RCLCPP_ERROR(logger_, "Joint '%s': invalid calibration", j.name.c_str());
      return false;
    }

    if (info.command_interfaces.size() != 1 ||
      info.command_interfaces.front().name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_ERROR(
        logger_, "Joint '%s' must have exactly one 'position' command interface",
        j.name.c_str());
      return false;
    }
    for (const auto & iface : info.state_interfaces) {
      const auto it = std::find_if(
        kJointStateNames.begin(), kJointStateNames.end(),
        [&](const char * n) {return iface.name == n;});
      if (it == kJointStateNames.end()) {
        RCLCPP_ERROR(
          logger_, "Joint '%s': unknown state interface '%s'", j.name.c_str(),
          iface.name.c_str());
        return false;
      }
      j.exported[static_cast<size_t>(it - kJointStateNames.begin())] = true;
    }
    if (!j.exported[kPosition]) {
      RCLCPP_ERROR(logger_, "Joint '%s' must export a 'position' state interface", j.name.c_str());
      return false;
    }
    joints_.push_back(j);
  }
  return true;
}

bool InspireHandSystem::read_sensors()
{
  std::array<bool, ih::kNumTactile> used{};
  tactiles_.clear();
  tactiles_.reserve(info_.sensors.size());
  for (const auto & info : info_.sensors) {
    Tactile t;
    t.name = info.name;
    int index = -1;
    if (!parse_number(info.parameters, "tactile_index", index) || index < 0 ||
      index >= static_cast<int>(ih::kNumTactile) || used[index])
    {
      RCLCPP_ERROR(
        logger_, "Sensor '%s': parameter 'tactile_index' must be a unique value in [0, %zu)",
        t.name.c_str(), ih::kNumTactile);
      return false;
    }
    used[index] = true;
    t.index = static_cast<size_t>(index);
    for (const auto & iface : info.state_interfaces) {
      const auto it = std::find_if(
        kTactileStateNames.begin(), kTactileStateNames.end(),
        [&](const char * n) {return iface.name == n;});
      if (it == kTactileStateNames.end()) {
        RCLCPP_ERROR(
          logger_, "Sensor '%s': unknown state interface '%s'", t.name.c_str(),
          iface.name.c_str());
        return false;
      }
      t.exported[static_cast<size_t>(it - kTactileStateNames.begin())] = true;
    }
    tactiles_.push_back(t);
  }
  return true;
}

// ── 生命週期 ─────────────────────────────────────────────────

CallbackReturn InspireHandSystem::on_configure(const rclcpp_lifecycle::State &)
{
  driver_ = std::make_unique<ih::HandDriver>(driver_config_);
  if (!driver_->open(port_, baudrate_)) {
    RCLCPP_ERROR(
      logger_, "Failed to open %s @ %d: %s", port_.c_str(), baudrate_,
      driver_->last_error().c_str());
    driver_.reset();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    logger_, "Opened %s @ %d (hand_id %d)", port_.c_str(), baudrate_, driver_config_.hand_id);
  return CallbackReturn::SUCCESS;
}

CallbackReturn InspireHandSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  driver_.reset();
  has_state_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn InspireHandSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!driver_) {
    RCLCPP_ERROR(logger_, "Driver is not configured");
    return CallbackReturn::ERROR;
  }
  // 速度在背景輪詢開始前以同步請求設定，同時確認手有回應
  if (!driver_->set_speed(static_cast<int16_t>(speed_))) {
    const auto s = driver_->get_stats();
    RCLCPP_ERROR(
      logger_,
      "No response from hand on %s (hand_id %d): %s (timeouts %lu, checksum errors %lu, "
      "bad responses %lu). Check wiring, hand_id and baudrate (inspire_hand_cli state).",
      port_.c_str(), driver_config_.hand_id, driver_->last_error().c_str(),
      static_cast<unsigned long>(s.timeouts), static_cast<unsigned long>(s.checksum_errors),
      static_cast<unsigned long>(s.bad_responses));
    return CallbackReturn::ERROR;
  }
  if (!driver_->start()) {
    RCLCPP_ERROR(logger_, "Failed to start driver: %s", driver_->last_error().c_str());
    return CallbackReturn::ERROR;
  }

  // 等到第一筆狀態，指令才能從量測位置開始，避免啟動時跳動
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(activate_timeout_ms_);
  while (!driver_->get_latest(latest_)) {
    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_ERROR(logger_, "No joint state within %d ms", activate_timeout_ms_);
      driver_->stop();
      return CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(kActivatePollPeriod);
  }
  apply_state(latest_);
  for (auto & j : joints_) {
    j.command = j.state[kPosition];
  }
  // 視為已送出目前位置：之後只有指令偏離超過死區才會寫入
  last_sent_ = latest_.joints.angle;
  RCLCPP_INFO(logger_, "Hand is alive, polling in background");
  return CallbackReturn::SUCCESS;
}

CallbackReturn InspireHandSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (driver_) {
    driver_->stop();
  }
  has_state_ = false;
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> InspireHandSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (auto & j : joints_) {
    for (size_t i = 0; i < kJointStateNames.size(); ++i) {
      if (j.exported[i]) {
        interfaces.emplace_back(j.name, kJointStateNames[i], &j.state[i]);
      }
    }
  }
  for (auto & t : tactiles_) {
    for (size_t i = 0; i < kTactileStateNames.size(); ++i) {
      if (t.exported[i]) {
        interfaces.emplace_back(t.name, kTactileStateNames[i], &t.state[i]);
      }
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> InspireHandSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (auto & j : joints_) {
    interfaces.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.command);
  }
  return interfaces;
}

// ── 週期 ─────────────────────────────────────────────────────

void InspireHandSystem::apply_state(const ih::HandState & s)
{
  for (auto & j : joints_) {
    const size_t k = j.hw_index;
    j.state[kPosition] = j.calibration.to_rad(s.joints.angle[k]);
    // 手不回報速度
    j.state[kVelocity] = 0.0;
    j.state[kEffort] = s.joints.force[k] * kGramToNewton;
    j.state[kCurrent] = s.joints.current[k] * kMilliToUnit;
    j.state[kError] = static_cast<double>(s.joints.error[k]);
    j.state[kStatus] = static_cast<double>(s.joints.status[k]);
    j.state[kTemperature] = static_cast<double>(s.joints.temperature[k]);
  }
  if (s.has_tactile) {
    for (auto & t : tactiles_) {
      t.state[0] = s.tactile.normal[t.index] * kTactileToNewton;
      t.state[1] = s.tactile.tangent[t.index] * kTactileToNewton;
      t.state[2] = static_cast<double>(s.tactile.direction[t.index]);
    }
  }
  last_sequence_ = s.sequence;
  has_state_ = true;
}

return_type InspireHandSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!driver_ || !driver_->is_running()) {
    return return_type::OK;
  }
  // try_lock 拿不到（背景 thread 正在更新）時沿用上一筆
  if (driver_->get_latest(latest_) && latest_.sequence != last_sequence_) {
    apply_state(latest_);
  }

  const auto age_ms = driver_->ms_since_last_state();
  if (!age_ms || *age_ms > data_timeout_ms_) {
    const auto s = driver_->get_stats();
    RCLCPP_WARN_THROTTLE(
      logger_, throttle_clock_, kWarnThrottleMs,
      "No new hand state for %.0f ms (timeout %.0f ms; timeouts %lu, checksum errors %lu, "
      "bad responses %lu, io errors %lu)",
      age_ms.value_or(std::numeric_limits<double>::infinity()), data_timeout_ms_,
      static_cast<unsigned long>(s.timeouts), static_cast<unsigned long>(s.checksum_errors),
      static_cast<unsigned long>(s.bad_responses), static_cast<unsigned long>(s.io_errors));
    if (error_on_timeout_) {
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

return_type InspireHandSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!driver_ || !driver_->is_running() || !has_state_) {
    return return_type::OK;
  }

  bool changed = false;
  for (const auto & j : joints_) {
    const size_t k = j.hw_index;
    // NaN 指令（controller 尚未寫入）時維持上次送出的值
    int raw = std::isfinite(j.command) ? j.calibration.to_raw(j.command) : last_sent_[k];
    if (max_jump_raw_ > 0) {
      // 以手回報的原始值為基準限制單次的移動量
      const int measured = latest_.joints.angle[k];
      raw = std::clamp(raw, measured - max_jump_raw_, measured + max_jump_raw_);
    }
    if (std::abs(raw - last_sent_[k]) > command_deadband_raw_) {
      target_[k] = static_cast<int16_t>(raw);
      changed = true;
    } else {
      target_[k] = last_sent_[k];
    }
  }
  // lock 被佔用時不更新 last_sent_，下週期重試
  if (changed && driver_->set_command(target_)) {
    last_sent_ = target_;
  }
  return return_type::OK;
}

}  // namespace inspire_hands_rh5dg2_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  inspire_hands_rh5dg2_hardware::InspireHandSystem, hardware_interface::SystemInterface)
