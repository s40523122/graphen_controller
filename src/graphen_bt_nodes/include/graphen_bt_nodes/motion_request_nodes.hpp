#ifndef GRAPHEN_BT_NODES__MOTION_REQUEST_NODES_HPP_
#define GRAPHEN_BT_NODES__MOTION_REQUEST_NODES_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "graphen_interfaces/msg/motion_request.hpp"
#include "graphen_interfaces/msg/motion_request_status.hpp"
#include "rclcpp/rclcpp.hpp"

namespace graphen::bt {

// 外部以 index 請求播放動作（graphen_interfaces/MotionRequest，例如 graphen_http_bridge 送出）。
// 這兩個節點只負責收送，index 對應哪個動作、是否允許都由樹決定（見 graphen_bt/trees/motion_request.xml）。

// 取出一個尚未處理的請求。
//
// 有新請求時輸出 request_id / index 並回傳 SUCCESS，沒有時回傳 FAILURE（每個請求只會被取出一次）。
// 兩次 tick 之間收到多個請求時只保留最新的一個，被蓋掉的直接回報 rejected（reason 為 busy）：
// 外部連續送出時，以最後一個為準。
//
// 同一個 ROS node 上 topic 相同的 TakeMotionRequest 共用同一個佇列（與訂閱）：一個請求只會被其中一個取出。
// 樹可以在不同的分支各放一個（例如 demo_actions.xml：Dispatch 取出要執行的請求，
// 動作進行中由 RejectWhileBusy 取出並回報 busy），先被 tick 的先取得。
//
// Ports：
//   topic        (string) 只在建構時讀取，請求的 topic
//   status_topic (string) 只在建構時讀取，回報被蓋掉的請求用；共用佇列時以第一個建立的節點為準
//   request_id   (string, output)
//   index        (int, output)
class TakeMotionRequest : public BT::SyncActionNode {
public:
  TakeMotionRequest(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  using Request = graphen_interfaces::msg::MotionRequest;
  using Status = graphen_interfaces::msg::MotionRequestStatus;

  // 尚未取出的請求與它的訂閱；同一個 node + topic 的節點共用
  struct Inbox {
    std::mutex mutex;
    std::optional<Request> pending;
    rclcpp::Publisher<Status>::SharedPtr status_publisher;
    rclcpp::Subscription<Request>::SharedPtr subscription;
  };

  static std::shared_ptr<Inbox> shared_inbox(
    const rclcpp::Node::SharedPtr & node, const std::string & topic,
    const std::string & status_topic);

  std::shared_ptr<Inbox> inbox_;
};

// 回報一個請求的處理狀態（發布 MotionRequestStatus），一律回傳 SUCCESS，可以直接放在 Sequence 中。
//
// Ports：
//   topic        (string) 只在建構時讀取
//   request_id   (string)
//   index        (int)
//   state        (string) accepted / rejected / started / finished / failed / preempted，
//                         其他值丟出 BT::RuntimeError
//   reason       (string) 預設空字串，給外部看的簡短英文（可能直接說給訪客聽）；
//                         busy / unknown action / disabled 為約定的值（MotionRequestStatus 的 REASON_*）
//   result_key   (string) 預設空字串；不是空字串時把 result_key = result_value 放進 result（例如猜拳的手勢）
//   result_value (string)
class ReportMotionRequest : public BT::SyncActionNode {
public:
  ReportMotionRequest(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  using Status = graphen_interfaces::msg::MotionRequestStatus;

  rclcpp::Publisher<Status>::SharedPtr publisher_;
  rclcpp::Logger logger_;
};

}  // namespace graphen::bt

#endif  // GRAPHEN_BT_NODES__MOTION_REQUEST_NODES_HPP_
