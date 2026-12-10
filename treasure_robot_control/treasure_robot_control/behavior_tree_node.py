import py_trees
import py_trees_ros
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from treasure_robot_interfaces.srv import JunctionDetection
import threading

class BatteryCheck(py_trees.behaviour.Behaviour):
    def __init__(self, name="检测危险"):
        super().__init__(name=name)
        self.blackboards=self.attach_blackboard_client(name="电池电量")
        self.blackboards.register_key(key="battery_level", access=py_trees.common.Access.READ)

    def update(self):
        #检测电池电量
        battery_level=self.blackboards.battery_level
        #电池没电时
        if battery_level<9.0:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

class DetectJunction(py_trees.behaviour.Behaviour):
    def __init__(self, name="检测路口"):
        super().__init__(name=name)
        self.bb=self.attach_blackboard_client(name="路口检测")
        self.bb.register_key(key="junction_detected", access=py_trees.common.Access.READ)

    def update(self):
        #检测路口
        msg=self.bb.junction_detected
        if msg==True:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE

class LineFollowing(py_trees.behaviour.Behaviour):
    def __init__(self, name="巡线"):
        super().__init__(name=name)
        #收速度消息
        self.bb=self.attach_blackboard_client(name="巡线速度")
        self.bb.register_key(key="v_speed", access=py_trees.common.Access.READ)
        self.bb.register_key(key="w_speed", access=py_trees.common.Access.READ)

    def setup(self,**kwargs):
        #发送速度消息
        self.node=kwargs['node']
        self.speed_publish=self.node.create_publisher(Twist,'cmd_vel',1)
    
    def update(self):
        if not self.bb.exists("v_speed") or not self.bb.exists("w_speed"):
            return py_trees.common.Status.RUNNING
        #获取速度
        v_speed=self.bb.v_speed
        w_speed=self.bb.w_speed
        #发布速度
        msg=Twist()
        msg.linear.x=v_speed
        msg.angular.z=w_speed
        self.speed_publish.publish(msg)

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        #停止小车
        msg=Twist()
        msg.linear.x=0.0
        msg.angular.z=0.0
        self.speed_publish.publish(msg)

#行为树
def tour_behavior_tree():
    # 1优先级：检查电池电量，是否脱线
    danger_solution=py_trees.composites.Selector(
        name="危险处理",
        memory=False,
        children=[
            # BatteryCheck(blackboards),
        ],
    )

    #2优先级：时间是否够回家
    go_home=py_trees.composites.Selector(
        name="回家处理",
        memory=False,
        children=[

        ],
    )

    #3优先级：是否找到宝藏
    find_treasure=py_trees.composites.Selector(
        name="找到宝藏",
        memory=False,
        children=[

        ],
    )

    #4优先级：到达路口
    reach_junction=py_trees.composites.Selector(
        name="到达路口",
        memory=False,
        children=[
            # DetectJunction(blackboards),
        ],
    )

    #5优先级：巡线
    line_following=py_trees.composites.Selector(
        name="巡线",
        memory=False,
        children=[
            LineFollowing(),
        ],
    )

    #优先级行为树
    priority_tree=py_trees.composites.Selector(
        name="优先级行为树",
        memory=False,
        children=[
            danger_solution,
            go_home,
            find_treasure,
            reach_junction,
            line_following,
        ],
    )

    #循线数据接收
    read_v_speed = py_trees_ros.subscribers.ToBlackboard(
        name="读取循线线速度",
        topic_name="/line_follow/v_speed",
        topic_type=Float32,
        qos_profile=rclpy.qos.QoSProfile(depth=1),
        blackboard_variables={"v_speed": "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    read_w_speed = py_trees_ros.subscribers.ToBlackboard(
        name="读取循线角速度",
        topic_name="/line_follow/w_speed",
        topic_type=Float32,
        qos_profile=rclpy.qos.QoSProfile(depth=1),
        blackboard_variables={"w_speed": "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    #路口检测数据接收
    read_junction_detected = py_trees_ros.subscribers.ToBlackboard(
        name="读取路口检测",
        topic_name="/junction_detected",
        topic_type=Float32,
        qos_profile=rclpy.qos.QoSProfile(depth=1),
        blackboard_variables={"junction_detected": "data"},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    #数据接收行为树
    receive_data_tree=py_trees.composites.Parallel(
        name="数据接收行为树",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            read_v_speed,
            read_w_speed,
            read_junction_detected,
        ],
    )

    #行为树根节点
    root=py_trees.composites.Parallel(
        name="根行为树",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[
            receive_data_tree,
            priority_tree,
        ],
    )

    return py_trees_ros.trees.BehaviourTree(root)

def main():
    rclpy.init()
    tree=tour_behavior_tree()
    
    try:
        tree.setup(timeout=15)
        tree.node.get_logger().info("行为树节点启动成功")
        tree.tick_tock(period_ms=10)
        rclpy.spin(tree.node)
    except KeyboardInterrupt:
        pass
    finally:
        tree.shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()