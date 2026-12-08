#include "graphen_bt_nodes/motion_request_nodes.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <utility>

#include "graphen_bt_nodes/ros_node.hpp"

namespace graphen::bt {

namespace {

constexpr const char * kDefaultRequestTopic = "/motion_request";
constexpr const char * kDefaultStatusTopic = "/motion_request/status";
// 請求與狀態都不能漏（外部在等回應），用 reliable；深度只是緩衝，請求本身只保留最新一個
constexpr std::size_t kQueueDepth = 20;

using Status = graphen_interfaces::msg::MotionRequestStatus;

bool is_valid_state(const std::string & state) {
  static const std::array<std::string, 6> kStates = {
    Status::ACCEPTED, Status::REJECTED, Status::STARTED, Status::FINISHED, Status::FAILED,
    Status::PREEMPTED};
  return std::find(kStates.begin(), kStates.end(), state) != kStates.end();
}

}  // namespace

TakeMotionRequest::TakeMotionRequest(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {
  const auto node = get_ros_node(config, name);

  std::string topic = kDefaultRequestTopic;
  getInput("topic", topic);
  std::string status_topic = kDefaultStatusTopic;
  getInput("status_topic", status_topic);
  inbox_ = shared_inbox(node, topic, status_topic);
}

std::shared_ptr<TakeMotionRequest::Inbox> TakeMotionRequest::shared_inbox(
  const rclcpp::Node::SharedPtr & node, const std::string & topic,
  const std::string & status_topic)
{
  // 節點只在建樹時（主 thread）建立，這個鎖只是保險；樹銷毀後佇列跟著釋放，留下過期的 weak_ptr
  static std::mutex registry_mutex;
  static std::map<std::string, std::weak_ptr<Inbox>> registry;
  std::lock_guard<std::mutex> registry_lock(registry_mutex);

  const auto key = std::string(node->get_fully_qualified_name()) + "|" + topic;
  if (auto existing = registry[key].lock()) {
    return existing;
  }

  auto inbox = std::make_shared<Inbox>();
  inbox->status_publisher = node->create_publisher<Status>(
    status_topic, rclcpp::QoS(kQueueDepth).reliable());
  // 佇列擁有訂閱，callback 只持有 weak_ptr，避免循環參照
  inbox->subscription = node->create_subscription<Request>(
    topic, rclcpp::QoS(kQueueDepth).reliable(),
    [weak_inbox = std::weak_ptr<Inbox>(inbox), logger = node->get_logger()](
      Request::ConstSharedPtr msg) {
      const auto inbox = weak_inbox.lock();
      if (!inbox) {
        return;
      }
      std::optional<Request> superseded;
      {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        superseded = std::exchange(inbox->pending, *msg);
      }
      RCLCPP_INFO(logger, "Motion request received: id %s, index %d",
        msg->request_id.c_str(), msg->index);
      if (superseded) {
        // 樹還沒取出就被新的蓋掉：外部仍在等這個請求的結果，直接回報
        Status status;
        status.request_id = superseded->request_id;
        status.index = superseded->index;
        status.state = Status::REJECTED;
        // 約定的原因（外部可能直接說給訪客聽），細節只留在 log
        status.reason = Status::REASON_BUSY;
        inbox->status_publisher->publish(status);
        RCLCPP_INFO(logger, "Motion request %s superseded by %s",
          superseded->request_id.c_str(), msg->request_id.c_str());
      }
    });
  registry[key] = inbox;
  return inbox;
}

BT::PortsList TakeMotionRequest::providedPorts() {
  return {
    BT::InputPort<std::string>("topic", kDefaultRequestTopic,
      "graphen_interfaces/MotionRequest topic"),
    BT::InputPort<std::string>("status_topic", kDefaultStatusTopic,
      "Status topic for requests superseded before being taken"),
    BT::OutputPort<std::string>("request_id", "ID of the request taken"),
    BT::OutputPort<int>("index", "Motion index of the request taken"),
  };
}

BT::NodeStatus TakeMotionRequest::tick() {
  std::optional<Request> request;
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    request = std::exchange(inbox_->pending, std::nullopt);
  }
  if (!request) {
    return BT::NodeStatus::FAILURE;
  }
  setOutput("request_id", request->request_id);
  setOutput("index", static_cast<int>(request->index));
  return BT::NodeStatus::SUCCESS;
}

ReportMotionRequest::ReportMotionRequest(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config), logger_(rclcpp::get_logger("BT")) {
  const auto node = get_ros_node(config, name);
  logger_ = node->get_logger();

  std::string topic = kDefaultStatusTopic;
  getInput("topic", topic);
  publisher_ = node->create_publisher<Status>(topic, rclcpp::QoS(kQueueDepth).reliable());
}

BT::PortsList ReportMotionRequest::providedPorts() {
  return {
    BT::InputPort<std::string>("topic", kDefaultStatusTopic,
      "graphen_interfaces/MotionRequestStatus topic"),
    BT::InputPort<std::string>("request_id", "ID of the request"),
    BT::InputPort<int>("index", "Motion index of the request"),
    BT::InputPort<std::string>("state",
      "accepted, rejected, started, finished, failed or preempted"),
    BT::InputPort<std::string>("reason", "", "Short English explanation for the client"),
    BT::InputPort<std::string>("result_key", "", "Name of a result value, empty for none"),
    BT::InputPort<std::string>("result_value", "", "Result value for result_key"),
  };
}

BT::NodeStatus ReportMotionRequest::tick() {
  Status status;
  if (!getInput("request_id", status.request_id) || status.request_id.empty()) {
    throw BT::RuntimeError("ReportMotionRequest: missing input [request_id]");
  }
  int index = 0;
  if (!getInput("index", index)) {
    throw BT::RuntimeError("ReportMotionRequest: missing input [index]");
  }
  status.index = index;
  if (!getInput("state", status.state) || !is_valid_state(status.state)) {
    throw BT::RuntimeError(
            "ReportMotionRequest: [state] must be accepted, rejected, started, finished, "
            "failed or preempted, got '" + status.state + "'");
  }
  getInput("reason", status.reason);
  std::string result_key;
  getInput("result_key", result_key);
  std::string result_value;
  if (!result_key.empty()) {
    if (!getInput("result_value", result_value)) {
      throw BT::RuntimeError("ReportMotionRequest: [result_value] is required with [result_key]");
    }
    status.result_keys.push_back(result_key);
    status.result_values.push_back(result_value);
  }

  publisher_->publish(status);
  const std::string result_text =
    result_key.empty() ? "" : ", " + result_key + " = " + result_value;
  RCLCPP_INFO(logger_, "Motion request %s (index %d): %s%s%s%s", status.request_id.c_str(),
    status.index, status.state.c_str(), status.reason.empty() ? "" : " - ",
    status.reason.c_str(), result_text.c_str());
  return BT::NodeStatus::SUCCESS;
}

}  // namespace graphen::bt
