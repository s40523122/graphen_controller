#ifndef INSPIRE_HANDS_RH5DG2_HARDWARE__INSPIRE_HAND_SYSTEM_HPP_
#define INSPIRE_HANDS_RH5DG2_HARDWARE__INSPIRE_HAND_SYSTEM_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "inspire_hands_rh5dg2_core/calibration.hpp"
#include "inspire_hands_rh5dg2_core/hand_driver.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace inspire_hands_rh5dg2_hardware {

// 一隻 RH5DG2 靈巧手（13 軸 + 8 個觸覺區域）的 ros2_control SystemInterface。
//
// 所有 RS485 I/O 都在 inspire_hands_rh5dg2::HandDriver 的背景 thread：
// read() 只取最新狀態、write() 只交出新指令，不阻塞控制迴圈。
// 關節與硬體軸的對應、校正值都來自 URDF 的 <param>（依關節名稱，不依賴出現順序），
// 參數說明見 urdf/inspire_hands_rh5dg2.ros2_control.xacro。
class InspireHandSystem : public hardware_interface::SystemInterface {
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // 每個關節匯出的 state interface，順序即 JointValues::state 的索引
  static constexpr std::array<const char *, 7> kJointStateNames{
    "position", "velocity", "effort", "current", "error", "status", "temperature"};
  static constexpr std::array<const char *, 3> kTactileStateNames{
    "tactile_normal", "tactile_tangent", "tactile_direction"};

  struct Joint {
    std::string name;
    size_t hw_index{0};
    inspire_hands_rh5dg2::JointCalibration calibration;
    std::array<bool, kJointStateNames.size()> exported{};
    std::array<double, kJointStateNames.size()> state{};
    double command{0.0};
  };

  struct Tactile {
    std::string name;
    size_t index{0};
    std::array<bool, kTactileStateNames.size()> exported{};
    std::array<double, kTactileStateNames.size()> state{};
  };

  bool read_hardware_parameters();
  bool read_joints();
  bool read_sensors();
  void apply_state(const inspire_hands_rh5dg2::HandState & s);

  rclcpp::Logger logger_{rclcpp::get_logger("InspireHandSystem")};
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};

  // 參數
  std::string port_;
  int baudrate_{115200};
  inspire_hands_rh5dg2::DriverConfig driver_config_;
  int speed_{800};
  double data_timeout_ms_{200.0};
  int activate_timeout_ms_{1000};
  bool error_on_timeout_{false};
  int command_deadband_raw_{10};
  int max_jump_raw_{0};

  std::vector<Joint> joints_;
  std::vector<Tactile> tactiles_;
  std::unique_ptr<inspire_hands_rh5dg2::HandDriver> driver_;

  // 週期內使用的暫存，避免在 read() / write() 中配置記憶體
  inspire_hands_rh5dg2::HandState latest_;
  uint64_t last_sequence_{0};
  bool has_state_{false};
  inspire_hands_rh5dg2::JointRaw last_sent_{};
  inspire_hands_rh5dg2::JointRaw target_{};
};

}  // namespace inspire_hands_rh5dg2_hardware

#endif  // INSPIRE_HANDS_RH5DG2_HARDWARE__INSPIRE_HAND_SYSTEM_HPP_
