#include "graphen_bt_nodes/random_choice.hpp"

#include <sstream>
#include <vector>

namespace graphen::bt {

RandomChoice::RandomChoice(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList RandomChoice::providedPorts() {
  return {
    BT::InputPort<std::string>("options", "Choices separated by ;"),
    BT::OutputPort<std::string>("value", "The chosen item"),
  };
}

BT::NodeStatus RandomChoice::tick() {
  std::string options;
  getInput("options", options);
  std::vector<std::string> items;
  std::istringstream stream(options);
  for (std::string item; std::getline(stream, item, ';'); ) {
    if (!item.empty()) {
      items.push_back(item);
    }
  }
  if (items.empty()) {
    throw BT::RuntimeError("RandomChoice: [options] must contain at least one item");
  }
  std::uniform_int_distribution<std::size_t> pick(0, items.size() - 1);
  setOutput("value", items[pick(generator_)]);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace graphen::bt
