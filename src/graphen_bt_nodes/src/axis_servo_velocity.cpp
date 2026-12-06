#include "graphen_bt_nodes/axis_servo_velocity.hpp"

#include <algorithm>
#include <cmath>

namespace graphen::bt {

namespace {

double required(const BT::TreeNode & node, const char * port) {
  double value = 0.0;
  if (!node.getInput(port, value) || !std::isfinite(value)) {
    throw BT::RuntimeError(std::string("AxisServoVelocity: missing or invalid input [") + port + "]");
  }
  return value;
}

}  // namespace

AxisServoVelocity::AxisServoVelocity(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList AxisServoVelocity::providedPorts() {
  return {
    BT::InputPort<double>("error", "Normalized image error (-1..1)"),
    BT::InputPort<double>("sign", "Error to joint direction (+1 / -1)"),
    BT::InputPort<double>("fov", "Field of view along this axis (deg), rough"),
    BT::InputPort<double>("gain", "Velocity per remaining angle (1/s)"),
    BT::InputPort<double>("v_max", "Maximum velocity (deg/s)"),
    BT::InputPort<double>("v_min", "Minimum non-zero velocity (deg/s)"),
    BT::InputPort<double>("v_step", "Velocity quantization step (deg/s)"),
    BT::InputPort<double>("latency", "Delay from image capture to the command taking effect (s)"),
    BT::InputPort<double>("stop", "Stop when the predicted error is within this (normalized)"),
    BT::InputPort<double>("start", "Restart after stopping only beyond this (normalized)"),
    BT::BidirectionalPort<double>("velocity", "Current velocity command of this axis (deg/s)"),
  };
}

BT::NodeStatus AxisServoVelocity::tick() {
  const double error = required(*this, "error");
  const double sign = required(*this, "sign");
  const double half_fov = required(*this, "fov") / 2.0;
  const double gain = required(*this, "gain");
  const double v_max = required(*this, "v_max");
  const double v_min = required(*this, "v_min");
  const double v_step = required(*this, "v_step");
  const double latency = required(*this, "latency");
  const double stop = required(*this, "stop");
  const double start = required(*this, "start");
  const double current = required(*this, "velocity");
  if (!(half_fov > 0.0) || !(gain > 0.0) || !(v_step > 0.0) || !(v_min > 0.0) ||
    !(v_max >= v_min) || latency < 0.0 || stop < 0.0 || start < stop)
  {
    throw BT::RuntimeError(
            "AxisServoVelocity: need fov, gain, v_step, v_min > 0, v_max >= v_min, "
            "latency, stop >= 0 and start >= stop");
  }

  const auto now = std::chrono::steady_clock::now();
  const bool moving = current != 0.0;
  // 樹在其他地方把速度歸零（目標遺失、命令失敗後送出 stop）：同樣視為剛停下
  if (!moving && last_output_ != 0.0) {
    stopped_at_ = now;
  }

  // 停著的軸：延遲期間的影像是停下前拍的，不採用；之後超過 start 才重新啟動
  if (!moving) {
    const bool settling = stopped_at_ &&
      now - *stopped_at_ < std::chrono::duration<double>(latency);
    if (settling || std::abs(error) <= start) {
      last_output_ = 0.0;
      last_abs_error_ = std::abs(error);
      setOutput("velocity", 0.0);
      return BT::NodeStatus::SUCCESS;
    }
  }

  // 預測的剩餘角度（deg，關節方向）：延遲期間頭會以目前的速度繼續轉
  const double remaining = sign * error * half_fov - current * latency;
  double velocity = 0.0;
  // 移動中預測會越過目標（剩餘角度與目前方向相反）：先停，不直接反向；
  // 等延遲期間過去、影像反映實際位置後，再依 start 門檻修正
  const bool overshooting = moving && remaining * current < 0.0;
  if (!overshooting && std::abs(remaining) > stop * half_fov) {
    double magnitude = std::min(gain * std::abs(remaining), v_max);
    // 以級距無條件捨去：速度只在跨過級距時改變，命令維持低頻；接近目標時偏慢而不是偏快
    magnitude = std::floor(magnitude / v_step) * v_step;
    magnitude = std::clamp(magnitude, v_min, v_max);
    // 同方向移動中只減速：降速後扣掉的「速度 × latency」變小，預測的剩餘角度會變大，
    // 不加限制時速度會忽快忽慢。只有影像誤差真的變大（目標在遠離）時才允許加速
    const bool same_direction = moving && remaining * current > 0.0;
    const bool target_receding = last_abs_error_ && std::abs(error) > *last_abs_error_;
    if (same_direction && !target_receding) {
      magnitude = std::min(magnitude, std::abs(current));
    }
    velocity = std::copysign(magnitude, remaining);
  }

  if (moving && velocity == 0.0) {
    stopped_at_ = now;
  }
  last_output_ = velocity;
  last_abs_error_ = std::abs(error);
  setOutput("velocity", velocity);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace graphen::bt
