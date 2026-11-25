import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np

class ImageDisplayNode(Node):
    def __init__(self):
        super().__init__('lane_detection')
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

            # Car position
            height, width = mask.shape
            car_center_x = width // 2
            car_center_y = int(height * 0.8)
            lane_center_y = int(height * 0.4)

            # Detect white contours
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            lanes = []

            for contour in contours:
                x, y, w, h = cv2.boundingRect(contour)

                if cv2.contourArea(contour) > 300 and y > 0:
                    M = cv2.moments(contour)

                    if M['m00'] != 0:
                        center_x = int(M['m10'] / M['m00'])
                        lanes.append(center_x)

            if len(lanes) == 2:
                # Calculate lane center
                lanes.sort()
                left_lane_x = lanes[0]
                right_lane_x = lanes[1]
                lane_center_x = (left_lane_x + right_lane_x) // 2

                # Draw steering arrow
                cv2.arrowedLine(frame,
                                (car_center_x, car_center_y),
                                (lane_center_x, lane_center_y),
                                (0, 255, 0), 3, cv2.LINE_AA)

                # Draw car position
                cv2.rectangle(frame,
                              (car_center_x - 5, car_center_y - 5),
                              (car_center_x + 5, car_center_y + 5),
                              (255, 0, 0), -1)
            else:
                # Lane detection failed
                cv2.rectangle(frame,
                              (car_center_x - 5, car_center_y - 5),
                              (car_center_x + 5, car_center_y + 5),
                              (0, 0, 255), -1)

                cv2.putText(frame, "WARNING",
                            (20, 40),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            1, (0, 0, 255), 2)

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
