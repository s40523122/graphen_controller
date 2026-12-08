#include "graphen_bt_nodes/fake_motion.hpp"

#include <cmath>

#include "rclcpp/rclcpp.hpp"

namespace graphen::bt {

FakeMotion::FakeMotion(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {}

BT::PortsList FakeMotion::providedPorts() {
  return {
    BT::InputPort<std::string>("motion", "Name of the simulated motion (for the log)"),
    BT::InputPort<double>("duration", "Simulated duration (s)"),
  };
}

BT::NodeStatus FakeMotion::onStart() {
  motion_.clear();
  getInput("motion", motion_);
  double duration = 0.0;
  if (!getInput("duration", duration) || !std::isfinite(duration) || duration < 0.0) {
    throw BT::RuntimeError("FakeMotion: [duration] must be a non-negative number");
  }
  deadline_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(duration));
  RCLCPP_INFO(rclcpp::get_logger("BT"), "FakeMotion: [ %s ] started (%.1f s, no command sent)",
    motion_.c_str(), duration);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FakeMotion::onRunning() {
  if (std::chrono::steady_clock::now() < deadline_) {
    return BT::NodeStatus::RUNNING;
  }
  RCLCPP_INFO(rclcpp::get_logger("BT"), "FakeMotion: [ %s ] finished", motion_.c_str());
  return BT::NodeStatus::SUCCESS;
}

void FakeMotion::onHalted() {
  RCLCPP_INFO(rclcpp::get_logger("BT"), "FakeMotion: [ %s ] halted", motion_.c_str());
}

}  // namespace graphen::bt
