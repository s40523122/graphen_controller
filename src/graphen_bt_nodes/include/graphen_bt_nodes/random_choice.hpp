#ifndef GRAPHEN_BT_NODES__RANDOM_CHOICE_HPP_
#define GRAPHEN_BT_NODES__RANDOM_CHOICE_HPP_

#include <random>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"

namespace graphen::bt {

// 從以 ; 分隔的選項中均勻隨機選一個（例如猜拳的 "rock;paper;scissors"），回傳 SUCCESS。
//
// Ports：
//   options (string) 以 ; 分隔，空的項目略過；至少要有一個
//   value   (string, output) 選中的項目
class RandomChoice : public BT::SyncActionNode {
public:
  RandomChoice(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  std::mt19937 generator_{std::random_device{}()};
};

}  // namespace graphen::bt

#endif  // GRAPHEN_BT_NODES__RANDOM_CHOICE_HPP_
