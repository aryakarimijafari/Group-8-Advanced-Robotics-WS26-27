import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np

class ImageDisplayNode(Node):
    def __init__(self):
        super().__init__('rectangle_detection')
        self.subscription = self.create_subscription(
            Image,
            '/camera_image',
            self.listener_callback,
            10)
        self.subscription
        self.bridge = CvBridge()

    def listener_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            print(e)
        else:
            # White color detection
            lower_color = np.array([0, 0, 170])
            upper_color = np.array([179, 65, 255])

            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, lower_color, upper_color)

            # Detect white contours
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if contours:
                contour = max(contours, key=cv2.contourArea)

                if cv2.contourArea(contour) > 300:
                    # Detect the four corners
                    epsilon = 0.02 * cv2.arcLength(contour, True)
                    corners = cv2.approxPolyDP(contour, epsilon, True)

                    if len(corners) == 4:
                        points = corners.reshape(4, 2).astype(float)

                        # Calculate edge lengths
                        lengths = [
                            np.linalg.norm(points[i] - points[(i + 1) % 4])
                            for i in range(4)
                        ]

                        # Calculate midpoints of opposite short edges
                        if lengths[0] + lengths[2] < lengths[1] + lengths[3]:
                            point1 = (points[0] + points[1]) / 2
                            point2 = (points[2] + points[3]) / 2
                        else:
                            point1 = (points[1] + points[2]) / 2
                            point2 = (points[3] + points[0]) / 2

                        point1 = tuple(point1.astype(int))
                        point2 = tuple(point2.astype(int))

                        # Draw orientation line
                        cv2.arrowedLine(frame, point1, point2,
                                 (0, 0, 255), 2, cv2.LINE_AA)
                        midpoint = ((point1[0] +point2[0]) // 2,(point1[1] + point2[1])// 2)
                        cv2.circle(frame,midpoint,4, (255,0,0),-1,cv2.LINE_AA)

            cv2.imshow('mask', mask)
            cv2.imshow('Camera Feed', frame)
            cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    image_display_node = ImageDisplayNode()
    try:
        rclpy.spin(image_display_node)
    except KeyboardInterrupt:
        pass
    finally:
        image_display_node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
