#ifndef GRAPHEN_BT_NODES__FAKE_MOTION_HPP_
#define GRAPHEN_BT_NODES__FAKE_MOTION_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"

namespace graphen::bt {

// 測試用：不送任何指令，只印出 log 並等待 duration 秒，模擬一個動作的執行時間。
// 動作內容還沒準備好時代替播放節點（PlayChoreo 等），讓樹的流程與外部介面可以先測試；
// 內容準備好後換成真的播放節點即可。
//
// Ports：
//   motion   (string) 模擬的動作名稱（只用於 log）
//   duration (double) 秒，>= 0
//
// 經過 duration 後回傳 SUCCESS，期間回傳 RUNNING；被 halt 時印出 log。
class FakeMotion : public BT::StatefulActionNode {
public:
  FakeMotion(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::string motion_;
  std::chrono::steady_clock::time_point deadline_;
};

}  // namespace graphen::bt

#endif  // GRAPHEN_BT_NODES__FAKE_MOTION_HPP_
