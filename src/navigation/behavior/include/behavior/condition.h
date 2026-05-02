#ifndef BEHAVIOR__CONDITION_H_
#define BEHAVIOR__CONDITION_H_

#include <chrono>
#include <string>

#include "behaviortree_cpp/condition_node.h"

namespace behavior
{

  class InRegionCondition: public BT::ConditionNode
  {
public:
    InRegionCondition(const std::string & name, const BT::NodeConfig & config)
      : BT::ConditionNode(name, config)
  {
    }

    static BT::PortsList providedPorts()
    {
      return {
               BT::InputPort < int > ("region_id", -1,
               "Expected region id. -1 means any valid region."),
               BT::InputPort < std::string > ("region_key", "region_int",
               "Blackboard key for region data")
      };
    }

    BT::NodeStatus tick() override
    {
      const auto region_key = getInput < std::string > ("region_key");
      if (!region_key) {
        throw BT::RuntimeError("[InRegion] missing input [region_key]: ", region_key.error());
      }

      int region_int = -1;
      if (!config().blackboard->get < int > (region_key.value(), region_int)) {
        resetTimer();
        return BT::NodeStatus::FAILURE;
      }

      if (region_int == 2) {
        const auto now = std::chrono::steady_clock::now();
        if (!timer_started_) {
          timer_started_ = true;
          timer_start_time_ = now;
          return BT::NodeStatus::FAILURE;
        }

        const auto elapsed = std::chrono::duration_cast < std::chrono::seconds >
          (now - timer_start_time_);
        if (elapsed.count() >= 10) {
          return BT::NodeStatus::SUCCESS;
        }

        return BT::NodeStatus::FAILURE;
      }

      resetTimer();

      const auto expected_region = getInput < int > ("region_id");
      if (!expected_region) {
        throw BT::RuntimeError("[InRegion] missing input [region_id]: ", expected_region.error());
      }

      if (expected_region.value() < 0) {
        return region_int >= 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      }

      return region_int ==
             expected_region.value() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

private:
    void resetTimer()
    {
      timer_started_ = false;
    }

    bool timer_started_ {false};
    std::chrono::steady_clock::time_point timer_start_time_ {};
  };

}  // namespace behavior

#endif  // BEHAVIOR__CONDITION_H_
