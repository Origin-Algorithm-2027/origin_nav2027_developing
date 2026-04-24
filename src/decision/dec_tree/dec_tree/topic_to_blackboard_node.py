import py_trees
from rclpy.node import Node
from rclpy.qos import QoSProfile
from referee_msg.msg import Referee
from rm_interfaces.msg import GimbalCmd
from std_msgs.msg import Bool
import rclpy



class TopicToBlackboardNode(Node):
    def __init__(self, qos_profile: QoSProfile | None = None):
        super().__init__('topic_to_blackboard_node')

        self.blackboard = py_trees.blackboard.Client(name='topic_to_blackboard')
        self.blackboard.register_key('Referee', py_trees.common.Access.WRITE)
        self.blackboard.register_key('Enemy_area', py_trees.common.Access.WRITE)
        self.blackboard.register_key('auto_aim', py_trees.common.Access.WRITE)
        self.blackboard.Referee = Referee()
        self.blackboard.Enemy_area = False
        self.blackboard.auto_aim = GimbalCmd()

        self.qos_profile = qos_profile or QoSProfile(depth=10)

        self.create_subscription(
            Referee,
            '/Referee',
            self._on_referee,
            self.qos_profile,
        )

        self.create_subscription(
            GimbalCmd,
            '/serial/process_gimbal_aft_inv',
            self._on_auto_aim,
            qos_profile=rclpy.qos.qos_profile_sensor_data,
        )


        
    def _on_referee(self, msg: Referee) -> None:
        self.blackboard.Referee = msg

    def _on_auto_aim(self, msg: GimbalCmd) -> None:
        self.blackboard.auto_aim = msg
        
