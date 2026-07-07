import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

import py_trees_ros
import py_trees

from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.qos import QoSProfile

from .topic_to_blackboard_node import TopicToBlackboardNode
from .tree.CheckNavState import CheckNavState
from .tree.GetDataFromYaml import GetDataFromYaml
from .tree.PubGoal import PubGoal
from .tree.BasicBehaviour import Condition, IfThenElse, Patrol, Switch
from .tree.ReachGoalDec import ReachGoalDec
from .tree.GimbalDec import GimbalDec
from .tree.Home import Home
from std_msgs.msg import Bool, Int32, Float32
from geometry_msgs.msg import Twist



"""

1. Sequence (且)
   顺序执行所有子节点；遇到 FAILURE 或 RUNNING 立即返回该状态，只有所有子节点都 SUCCESS 时才返回 SUCCESS。
   常用于“前置条件 + 执行动作”的流程链。

2. Selector (或)
   也可理解为 Fallback；顺序尝试子节点；遇到 SUCCESS 或 RUNNING 立即返回该状态，只有所有子节点都 FAILURE 时才返回 FAILURE。
   常用于“优先级选择”或“多个备选方案”。

3. Parallel
   同时 tick 所有子节点；返回状态由 policy 决定，例如 SuccessOnAll 表示全部 SUCCESS 才 SUCCESS，SuccessOnOne 表示任一 SUCCESS 即 SUCCESS。
   常用于多个检测、监听、更新任务并行执行。

4. Switch
   自定义 Composite；根据 blackboard 中指定变量的值选择并 tick 对应子节点，最终返回被选中子节点的 status；若无匹配且无默认子节点，则返回 FAILURE。
   常用于根据 mode / 状态机变量选择 attack、defence、patrol 等不同子树。

5. IfThenElse
   自定义 Composite；先 tick condition 子节点，condition 返回 SUCCESS 时执行 then_child，返回 FAILURE 时执行 else_child，返回 RUNNING 时自身返回 RUNNING；最终返回被执行分支的 status。
   常用于“如果条件成立则执行 A，否则执行 B”的二分支逻辑。


"""

"""
几点修改说明：
1. patrol类中的random参数定义：
    0   内部点按照固定顺序不巡逻
    1   内部点随机巡逻
    2   外部点随机巡逻

2.patrol类中name的声明：
    请和yaml文件中的点对应，记得在yaml中补充声明
"""


# ---------------- START 数据预处理 Parallel ----------------
def create_get_data(node,qos_profile,nav):
    get_data = py_trees.composites.Parallel(
        name="get_data",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll()
    )

    get_data_from_yaml = GetDataFromYaml(
        name="get_data_from_yaml",
        yaml_name="rm_test",
        node=node
    )

    check_nav_state = CheckNavState(
        name="check_nav_state",
        nav=nav,
        node=node
    )

    
    get_data.add_children(
        [get_data_from_yaml,check_nav_state]
    )

    return get_data
# ---------------- END 数据预处理 Parallel ----------------


# ------------ START SUBTREE  回家 ----------------
def condition_home(patrol):
        # return False
        is_hp_full = (patrol.blackboard.Referee.remain_hp >= 399)
        is_hp_low = (patrol.blackboard.Referee.remain_hp < patrol.yaml.blood_limit)
        is_bullet_low = (patrol.blackboard.Referee.bullet_remaining_num_17mm < 75)
        is_bullet_empty = (patrol.blackboard.Referee.bullet_remaining_num_17mm <= 0)
        is_final_minute = (patrol.blackboard.Referee.stage_remain_time <=62)
        patrol.got_bullet = False #在家里这一刻拿到弹了
        # print(f"got_bullet_in_final_minute:{patrol.got_bullet_in_final_minute},{patrol.got_bullet}")
        '''
        #     需要回家需要满足的条件：
        #     case1： 比赛前六分钟没血或没弹就回家，直到血量满且子弹足

        #     case2： 进入最后一分钟，没有在最后一分钟拿到弹，且血低或弹尽，直到血回满并且拿到弹再走

        #     case3： 最后一分钟并且在最后一分钟拿到过弹后，仅血量不足回家,血回满再走人

        #     都需要进行的：判断当前在补给区，并且距离下一波发弹的时间小于10s,则等待12s


        '''
        if is_final_minute:
            patrol.got_bullet =(patrol.blackboard.Referee.bullet_remaining_num_17mm - patrol.bullet_remain_last > 200) 
            
        #  最后一分钟并且拿到过弹后，仅血量不足回家,血回满再走
        if  patrol.got_bullet_in_final_minute :
            if is_hp_low:
                return True
            elif (not is_hp_full) and patrol.blackboard.dec_now.rsplit("_", 1)[0] == "home":
                return True
        else: #其他情况 没血或者没弹回家，补充满再走
            if is_hp_low or is_bullet_empty: 
                return True
            # elif patrol.waiting_for == "home_phase_12s":
            #     return True
            elif ((not is_hp_full) or is_bullet_low) and patrol.blackboard.dec_now.rsplit("_", 1)[0] == "home"  : #血量没回满或者子弹不足，继续在家呆着
                return True
        return False

# ---------------- END  回家 ----------------





###################### MAIN TREE START ######################
def create_main_tree(node, qos_profile, nav):
    first_layer = py_trees.composites.Selector(
        name="first_layer_selector",
        memory=False
    )



    goto_home = Home(
        name="home",
        node=node,
        nav=nav,
        condition_func = condition_home,
        points_key="home"
    )


    mid_layer = py_trees.composites.Sequence(
        name="no_first_home",
        memory=False,
    )

    mid_condition = Condition(
        name="mid_step",
        node=node,
        keys=["first_reach_home"],
        condition_func=lambda value: value["first_reach_home"] == False
    )


    goto_mid = Patrol(
        name="mid",
        node=node,
        nav=nav,
        random=0,
        points_key="mid",
    )

    mid_layer.add_children([mid_condition,goto_mid])


    goto_start = Patrol(
        name="start",
        node=node,
        nav=nav,
        random=0,
        points_key="start",
    )

    first_layer.add_children([goto_home,mid_layer,goto_start])
    return first_layer

###################### MAIN TREE END ######################




# ---------------- START 发布点以及对应的决策 --------------------------------
def create_pub_goal_and_behaviour(node, qos_profile, nav):
    pub_goal_and_behaviour = py_trees.composites.Sequence(
        name="pub_goal_and_behaviour_sequence",
        memory=False
    )

    pub_goal = PubGoal(
        name="pub_goal",
        nav=nav
    )

    nav_pitch = ReachGoalDec(
        name="PitchDec",
        node=node,
        topic_name="/serial/nav_pitch",
        condition=lambda bb: bb.dec_now.rsplit("_", 1)[0] == "mid" # 不提取uuid！
    )
 
    pub_goal_and_behaviour.add_children([ pub_goal,nav_pitch])

    return pub_goal_and_behaviour



# ---------------- END 发布点以及对应的决策 --------------------------------



def create_root_tree(node, qos_profile, nav):
    root = py_trees.composites.Sequence(
        name="root",
        memory=False,
    )
    root.add_children([
        create_get_data(node, qos_profile, nav),
        create_main_tree(node, qos_profile, nav),
        create_pub_goal_and_behaviour(node,qos_profile,nav)
    ])
    return root



def main(args = None):
    rclpy.init(args=args)
    qos_profile = QoSProfile(depth=10)
    receiver_node = TopicToBlackboardNode(qos_profile=qos_profile)
    node = Node("tree_node")
    nav = BasicNavigator()
    period_ms = 100
    root = create_root_tree(node, qos_profile, nav)
    tree = py_trees_ros.trees.BehaviourTree(root)
    tree.setup(node=node)
    tree.tick_tock(period_ms=period_ms)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(receiver_node)
    print(py_trees.display.ascii_tree(root))
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        receiver_node.destroy_node()
    rclpy.shutdown()
