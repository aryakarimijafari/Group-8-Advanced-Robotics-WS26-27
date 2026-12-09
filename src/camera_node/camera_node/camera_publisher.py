import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')
        cv2.setNumThreads(1)

        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher_ = self.create_publisher(Image,'camera_image',qos)
        self.br = CvBridge()

        self.cap = cv2.VideoCapture(0)

        if not self.cap.isOpened():
            raise RuntimeError('Could not open camera')

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,864)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)

        self.timer = self.create_timer(0.02,self.timer_callback)
        self.get_logger().info(
            f'Camera started: {self.cap.get(cv2.CAP_PROP_FPS):.1f} FPS')

    def timer_callback(self):
        ret,frame = self.cap.read()

        if not ret:
            self.get_logger().error('Error capturing image')
            return

        msg = self.br.cv2_to_imgmsg(frame,encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.publisher_.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
