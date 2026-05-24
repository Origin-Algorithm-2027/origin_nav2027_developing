import py_trees
import yaml
from rclpy.node import Node
from py_trees.common import Status
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from .parameter import *
from std_msgs.msg import Bool


class CheckNavState(py_trees.behaviour.Behaviour):
    '''
        检查导航状态
    '''
    def __init__(self, name: str, nav: BasicNavigator, node: Node):
        super().__init__(name)
        self.blackboard = self.attach_blackboard_client()
        self.blackboard.register_key("running",py_trees.common.Access.READ)
        self.blackboard.register_key("running",py_trees.common.Access.WRITE)
        self.blackboard.register_key("reach_goal",py_trees.common.Access.WRITE)
        self.blackboard.register_key("dec_now",py_trees.common.Access.READ)


        self.nav = nav
        self.blackboard.running = Bool()
        self.blackboard.running.data = False
        self.node = node
        self.blackboard.reach_goal = False


    def update(self):
        if not self.blackboard.running.data:
            return Status.SUCCESS
        
        if self.nav.isTaskComplete():
            self.blackboard.running.data = False

            if self.nav.getResult() == TaskResult.SUCCEEDED:
                self.node.get_logger().info("success")
                self.blackboard.reach_goal = True
            else:
                self.node.get_logger().info("fail")
                self.nav.clearAllCostmaps()
                self.blackboard.reach_goal = False
        else:
            pass
            #print(self.nav.getFeedback())

        return Status.SUCCESS