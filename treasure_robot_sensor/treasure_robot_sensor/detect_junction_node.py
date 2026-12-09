import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
import cv2
import numpy as np
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

class DetectJunctionNode(Node):
    def __init__(self):
        super().__init__('detect_junction_node')

        self.bridge = CvBridge()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        #获取处理好的二值图像
        self.image_sub = self.create_subscription(Image, '/debug_image_2', self.image_callback, qos)

        self.image_pub = self.create_publisher(Image, '/debug_image_3', qos)

        self.get_logger().info('检测路口节点启动成功')

    def image_callback(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, 'mono8')

        #对二值图像进行骨架化，得到骨架图像
        skeleton=cv2.ximgproc.thinning(image,thinningType=cv2.ximgproc.THINNING_ZHANGSUEN)
        h,w=skeleton.shape

        #检测路口
        for i in range(1, h-1):
            for j in range(1, w-1):
                if skeleton[i, j] == 255:
                    #统计周围8个邻居的像素值
                    neighbors = skeleton[i-1:i+2, j-1:j+2]
                    #统计白色像素数量，减去自己
                    white_count=np.sum(neighbors==255)-1
                    #如果周围白色像素数量大于等于3，则认为该点是路口
                    if white_count >= 3:
                        # 在彩色图上用红圈标出路口
                        cv2.circle(skeleton, (j, i), 10, (0, 0, 255), -1)

        #发布处理后的骨架图
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(skeleton, 'mono8'))

def main():
    rclpy.init()
    node = DetectJunctionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        node.destroy_node()

if __name__ == '__main__':
    main()
