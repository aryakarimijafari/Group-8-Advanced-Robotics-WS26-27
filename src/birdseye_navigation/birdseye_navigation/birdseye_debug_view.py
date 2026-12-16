"""One rqt_image frame: camera (left) and navigation mask (right).

Both panels show the robot and the path it is following. The right panel
also shows the next target point. Open it with:
    ros2 run rqt_image_view rqt_image_view /birdseye/debug_view
"""
import json

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .birdseye_calibration import Birdseye
from .configuration import BIRDSEYE, CAMERA, resolvePath

SCALE = BIRDSEYE['pixels_per_metre']
X_MIN, X_MAX = BIRDSEYE['x_min_m'], BIRDSEYE['x_max_m']
Y_MIN, Y_MAX = BIRDSEYE['y_min_m'], BIRDSEYE['y_max_m']

PATH_COLOUR = (0, 255, 0)
TARGET_COLOUR = (0, 255, 255)
ROBOT_COLOUR = (0, 0, 255)
TEXT_COLOUR = (255, 255, 255)


def toPixel(points):
    """Robot frame (x forward, y left, metres) to bird's-eye pixels.

    Same mapping as lane_geometry.toPixel, so the overlay lines up with the mask.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    u = (Y_MAX - p[:, 1]) * SCALE
    v = (X_MAX - p[:, 0]) * SCALE
    return np.column_stack((u, v)).round().astype(np.int32)


class BirdseyeDebugView(Node):
    def __init__(self):
        super().__init__('birdseye_debug_view')
        self.declare_parameter('mask_topic', '/birdseye/nav_mask')
        self.declare_parameter('period_s', 0.2)

        self.bridge = CvBridge()
        self.birdseye = Birdseye(resolvePath(CAMERA['calibration_file']))
        self.inverseH = np.linalg.inv(self.birdseye.H)

        self.camera = None
        self.mask = None
        self.motion = {}

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/camera_image', self.onCamera, qos)
        self.create_subscription(
            Image, self.get_parameter('mask_topic').value, self.onMask, qos)
        self.create_subscription(String, '/birdseye/motion_preview', self.onMotion, 10)

        self.publisher = self.create_publisher(Image, '/birdseye/debug_view', 1)
        self.create_timer(self.get_parameter('period_s').value, self.render)

    def onCamera(self, msg):
        self.camera = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def onMask(self, msg):
        self.mask = self.bridge.imgmsg_to_cv2(msg, 'mono8')

    def onMotion(self, msg):
        try:
            self.motion = json.loads(msg.data)
        except ValueError:
            self.motion = {}

    def cameraPixels(self, points):
        """Map robot-frame ground points into the camera image.

        Points inside the blind zone (x < X_MIN) are dropped: the camera
        cannot see them, so the projection there is not meaningful.
        """
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        p = p[p[:, 0] >= X_MIN]
        if len(p) == 0:
            return np.empty((0, 2))
        q = cv2.perspectiveTransform(p.reshape(-1, 1, 2), self.inverseH).reshape(-1, 2)
        q = q[np.isfinite(q).all(axis=1)]
        return np.clip(q, -1e4, 1e4)

    def render(self):
        if self.camera is None:
            return
        if self.mask is None:       # navigation not running yet: show the camera only
            self.mask = np.zeros((round((X_MAX - X_MIN) * SCALE) + 1,
                                  round((Y_MAX - Y_MIN) * SCALE) + 1), np.uint8)

        m = self.motion
        path = np.asarray(m.get('path_m', []), dtype=float).reshape(-1, 2)
        target = m.get('target_m')
        cam = self.camera.copy()

        # Camera panel: the planned path and the next target, projected from ground.
        camPath = self.cameraPixels(path)
        if len(camPath) >= 2:
            cv2.polylines(cam, [camPath.round().astype(np.int32).reshape(-1, 1, 2)],
                          False, PATH_COLOUR, 2, cv2.LINE_AA)
        if target is not None and len(target) == 2:
            camTarget = self.cameraPixels([target])
            if len(camTarget):
                t = tuple(int(a) for a in camTarget[0].round())
                cv2.circle(cam, t, 6, TARGET_COLOUR, -1)

        # Mask panel: the bird's-eye mask with the robot, path and target.
        bev = cv2.cvtColor(self.mask, cv2.COLOR_GRAY2BGR)
        origin = toPixel([[0.0, 0.0]])[0]
        if len(path) >= 2:
            cv2.polylines(bev, [toPixel(path).reshape(-1, 1, 2)],
                          False, PATH_COLOUR, 1, cv2.LINE_AA)
        if target is not None and len(target) == 2:
            t = toPixel([target])[0]
            cv2.line(bev, tuple(int(a) for a in origin), tuple(int(a) for a in t),
                     TARGET_COLOUR, 1, cv2.LINE_AA)
            cv2.circle(bev, tuple(int(a) for a in t), 4, TARGET_COLOUR, -1)
        ox, oy = int(origin[0]), int(origin[1])
        robot = np.array([[ox, oy - 9], [ox - 6, oy + 6], [ox + 6, oy + 6]], np.int32)
        cv2.fillConvexPoly(bev, robot, ROBOT_COLOUR)

        # Scale the bird's-eye panel to the camera height so both fit in one frame.
        height = cam.shape[0]
        bh, bw = bev.shape[:2]
        bev = cv2.resize(bev, (max(1, round(bw * height / bh)), height),
                         interpolation=cv2.INTER_NEAREST)

        lines = [
            (f"{m.get('state', '-')} | {m.get('reason', 'no command')}", TEXT_COLOUR),
            (f"Confidence: {float(m.get('confidence', 0.)):.2f}", TEXT_COLOUR),
            (f"v: {float(m.get('linear_velocity_mps', 0.)):.2f} m/s  "
             f"w: {float(m.get('angular_velocity_deg_s', 0.)):.0f} deg/s", TEXT_COLOUR),
            (f"Valid: {bool(m.get('valid', False))}  Mode: {m.get('mode', '-')}", TEXT_COLOUR),
        ]
        for i, (text, colour) in enumerate(lines):
            cv2.putText(cam, text, (6, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, colour, 1, cv2.LINE_AA)
        cv2.putText(bev, 'robot: red   path: green   target: yellow', (6, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, TEXT_COLOUR, 1, cv2.LINE_AA)

        canvas = np.hstack((cam, bev))
        msg = self.bridge.cv2_to_imgmsg(canvas, 'bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'robot'
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BirdseyeDebugView()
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
