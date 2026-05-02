#ifndef BEHAVIOR__ACTION_H_
#define BEHAVIOR__ACTION_H_

#include <string>

#include "behaviortree_cpp/action_node.h"

namespace behavior
{

  struct EscapePlan
  {
    double backup_distance_m {3.0};
    double backup_speed_mps {0.2};
  };

  class EscapeAction: public BT::SyncActionNode
  {
public:
    EscapeAction(const std::string & name, const BT::NodeConfig & config)
      : BT::SyncActionNode(name, config)
  {
    }

    static BT::PortsList providedPorts()
    {
      return {
               BT::InputPort < double > ("backup_distance_m", 5.0,
                "Escape backup distance in meters"),
               BT::InputPort < double > ("backup_speed_mps", 0.2, "Escape backup speed in m/s"),
               BT::InputPort < std::string > ("command_key", "escape_plan",
               "Blackboard key to publish escape plan"),
               BT::OutputPort < double > ("active_backup_distance_m",
               "Effective backup distance in meters"),
               BT::OutputPort < double > ("active_backup_speed_mps",
               "Effective backup speed in m/s")
      };
    }

    BT::NodeStatus tick() override
    {
      auto plan = buildPlanFromPorts();
      plan.backup_distance_m = 5.0;
      const auto command_key = getInput < std::string > ("command_key");
      if (!command_key) {
        throw BT::RuntimeError("[Escape] missing input [command_key]: ", command_key.error());
      }

      setOutput("active_backup_distance_m", plan.backup_distance_m);
      setOutput("active_backup_speed_mps", plan.backup_speed_mps);

      config().blackboard->set < double > (command_key.value() + ".backup_distance_m",
      plan.backup_distance_m);
      config().blackboard->set < double > (command_key.value() + ".backup_speed_mps",
      plan.backup_speed_mps);
      config().blackboard->set < std::string > (command_key.value() + ".mode", "backward_line");

      return executePlan(plan);
    }

private:
    EscapePlan buildPlanFromPorts() const
    {
      EscapePlan plan;
      plan.backup_distance_m = 5.0;

      const auto backup_speed = getInput < double > ("backup_speed_mps");
      if (!backup_speed) {
        throw BT::RuntimeError("[Escape] missing input [backup_speed_mps]: ", backup_speed.error());
      }

      plan.backup_speed_mps = backup_speed.value();
      return plan;
    }

    BT::NodeStatus executePlan(const EscapePlan &)
    {
      return BT::NodeStatus::SUCCESS;
    }
  };

  class AlwaysSuccessAction: public BT::SyncActionNode
  {
public:
    AlwaysSuccessAction(const std::string & name, const BT::NodeConfig & config)
      : BT::SyncActionNode(name, config)
  {
    }

    static BT::PortsList providedPorts()
    {
      return {};
    }

    BT::NodeStatus tick() override
    {
      return BT::NodeStatus::SUCCESS;
    }
  };

}  // namespace behavior

#endif  // BEHAVIOR__ACTION_H_
