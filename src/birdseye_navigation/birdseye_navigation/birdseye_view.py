
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from .birdseye_calibration import Birdseye
from .configuration import CAMERA, BIRDSEYE, resolvePath
import cv2
import numpy as np

X_MIN, X_MAX = BIRDSEYE['x_min_m'], BIRDSEYE['x_max_m']
Y_MIN, Y_MAX = BIRDSEYE['y_min_m'], BIRDSEYE['y_max_m']
SCALE = BIRDSEYE['pixels_per_metre']

class BirdseyeView(Node):
    def __init__(self):
        super().__init__('birdseye_view')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.birdseye = Birdseye(resolvePath(CAMERA['calibration_file']))

        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)

        self.publisher_ = self.create_publisher(Image,'/birdseye/image',1)
        self.cropPublisher = self.create_publisher(Image,'/birdseye/cropped_image',1)
        self.subscription = self.create_subscription(Image,'/camera_image',self.callback,qos)

        w,h = self.birdseye.image_size
        valid = self.transform(np.full((h,w),255,np.uint8))
        points = cv2.findNonZero(valid)

        self.crop = cv2.boundingRect(points) if points is not None else None

    def transform(self,frame):
        return self.birdseye.transform(
            frame,
            x_range=(X_MIN,X_MAX),
            y_range=(Y_MIN,Y_MAX),
            scale=SCALE
        )

    def callback(self,msg):
        if (self.publisher_.get_subscription_count()==0 and
                self.cropPublisher.get_subscription_count()==0):
            return

        frame = self.bridge.imgmsg_to_cv2(msg,'bgr8')
        bev = self.transform(frame)

        if self.publisher_.get_subscription_count()>0:
            bevMsg = self.bridge.cv2_to_imgmsg(bev,'bgr8')
            bevMsg.header = msg.header
            self.publisher_.publish(bevMsg)

        if self.crop is not None and self.cropPublisher.get_subscription_count()>0:
            x,y,w,h = self.crop
            cropped = bev[y:y+h,x:x+w]
            cropped = cv2.resize(cropped,None,fx=3,fy=3,
                                 interpolation=cv2.INTER_LINEAR)

            cropMsg = self.bridge.cv2_to_imgmsg(cropped,'bgr8')
            cropMsg.header = msg.header
            self.cropPublisher.publish(cropMsg)

def main(args=None):
    rclpy.init(args=args)
    node = BirdseyeView()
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
