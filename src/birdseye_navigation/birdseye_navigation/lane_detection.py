
import json
import math
import time
import cv2
import numpy as np
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Empty
from cv_bridge import CvBridge
from .birdseye_calibration import Birdseye
from .configuration import CAMERA, resolvePath
from .lane_geometry import (
    LaneDetector, X_MIN, X_MAX, Y_MIN, Y_MAX,
    SCALE, MAX_AGE, localPoints
)

class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('birdseye_lane_detection')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()

        # Birdseye calibration
        calibrationPath = resolvePath(CAMERA['calibration_file'])
        if not calibrationPath.is_file():
            raise FileNotFoundError(calibrationPath)

        self.birdseye = Birdseye(calibrationPath)

        if self.birdseye.H.shape != (3,3) or not np.isfinite(self.birdseye.H).all():
            raise ValueError('Invalid calibration homography')

        self.inverseH = np.linalg.inv(self.birdseye.H)
        self.detector = LaneDetector()

        w,h = self.birdseye.image_size
        if (w,h) != (CAMERA['width'],CAMERA['height']):
            raise ValueError('Camera resolution differs from calibration')

        self.validMask = self.birdseye.transform(
            np.full((h,w),255,np.uint8),
            x_range=(X_MIN,X_MAX),
            y_range=(Y_MIN,Y_MAX),
            scale=SCALE
        )
        self.invalidMask = self.validMask != 255

        # Segmentation
        self.declare_parameter(
            'segmentation_mode','neural',
            ParameterDescriptor(read_only=True)
        )
        self.segmentationMode = self.get_parameter('segmentation_mode').value

        if self.segmentationMode not in ('neural','blue'):
            raise ValueError('Invalid segmentation mode')

        self.neural = None
        if self.segmentationMode == 'neural':
            from .neural_segmentation import NeuralSegmentation
            self.neural = NeuralSegmentation()

        self.declare_parameter('blue_h_min',90)
        self.declare_parameter('blue_h_max',135)
        self.declare_parameter('blue_s_min',60)
        self.declare_parameter('blue_v_min',40)
        self.updateBlue()

        # Odometry and path hints
        self.odomHistory = deque(maxlen=50)
        self.hint = None

        # Timing
        self.sequence = 0
        self.lastFrame = -math.inf
        self.lastProcess = -math.inf
        self.lastOverlay = -math.inf
        self.lastMask = -math.inf
        self.interval = 0.075
        self.debugInterval = 0.33

        # ROS communication
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.subscription = self.create_subscription(
            Image,'/camera_image',self.callback,qos
        )
        self.create_subscription(
            Odometry,'/birdseye/odom',self.odomCallback,10
        )
        self.create_subscription(
            String,'/birdseye/path_hint',self.hintCallback,1
        )
        self.create_subscription(
            Empty,'/race/odom_reset',self.resetHint,10
        )

        self.statusPub = self.create_publisher(
            String,'/birdseye/lane_status',1
        )
        self.overlayPub = self.create_publisher(
            Image,'/birdseye/lane_overlay',1
        )
        self.maskPub = self.create_publisher(
            Image,'/birdseye/mask',1
        )

        self.timer = self.create_timer(0.10,self.watchdog)

        self.get_logger().info(
            f'Lane detection started | Mode: {self.segmentationMode}'
        )
        self.get_logger().info(
            f'Camera timeout: {MAX_AGE*1000:.0f} ms'
        )
        self.get_logger().info(
            f'Calibration: {calibrationPath}'
        )

    def updateBlue(self):
        low = int(self.get_parameter('blue_h_min').value)
        high = int(self.get_parameter('blue_h_max').value)
        sat = int(self.get_parameter('blue_s_min').value)
        val = int(self.get_parameter('blue_v_min').value)

        if not (0 <= low <= high <= 179 and
                0 <= sat <= 255 and 0 <= val <= 255):
            raise ValueError('Invalid blue HSV thresholds')

        self.lowerBlue = np.array([low,sat,val],dtype=np.uint8)
        self.upperBlue = np.array([high,255,255],dtype=np.uint8)

    def resetHint(self,msg=None):
        self.hint = None
        self.odomHistory.clear()

    def hintCallback(self,msg):
        try:
            data = json.loads(msg.data)
            path = np.asarray(data['world_m'],dtype=float)
            stamp = int(data['source_stamp_ns'])/1e9

            if (path.ndim != 2 or path.shape[1] != 2 or
                not 5 <= len(path) <= 96 or
                not np.isfinite(path).all()):
                raise ValueError('Invalid path hint')

            self.hint = (stamp,path)

        except (ValueError,TypeError,KeyError,OverflowError):
            self.hint = None

    def odomCallback(self,msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2*(q.w*q.z+q.x*q.y),
            1-2*(q.y*q.y+q.z*q.z)
        )

        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        if not all(math.isfinite(a) for a in (t,p.x,p.y,yaw,v,w)):
            return

        if self.odomHistory and t <= self.odomHistory[-1][0]:
            self.resetHint()

        self.odomHistory.append(
            (t,np.array([p.x,p.y,yaw]),v,w)
        )

    def localHint(self,stamp):
        if self.hint is None or not self.odomHistory:
            return None

        t = stamp/1e9
        hintStamp,path = self.hint

        if not 0 <= t-hintStamp <= 0.35:
            return None

        times = np.array([p[0] for p in self.odomHistory])
        poses = np.array([p[1] for p in self.odomHistory])

        if times[0] <= t <= times[-1]:
            pose = np.array([
                np.interp(t,times,poses[:,0]),
                np.interp(t,times,poses[:,1]),
                np.interp(t,times,np.unwrap(poses[:,2]))
            ])

        elif 0 < t-times[-1] <= 0.08:
            _,pose,v,w = self.odomHistory[-1]
            pose = pose.copy()
            dt = t-times[-1]
            yaw = pose[2]+w*dt/2

            pose[:2] += v*dt*np.array([
                math.cos(yaw),math.sin(yaw)
            ])
            pose[2] += w*dt

        else:
            return None

        return localPoints(path,pose)

    def publish(self,result):
        msg = String()
        msg.data = json.dumps(
            result,allow_nan=False,separators=(',',':')
        )
        self.statusPub.publish(msg)

    def cameraAge(self,stamp):
        if not stamp:
            return None
        return (self.get_clock().now().nanoseconds-stamp)/1e9

    def watchdog(self):
        if time.monotonic()-self.lastFrame > MAX_AGE:
            self.detector.resetTracking()

            result = self.detector.lost('No fresh camera message')
            result.update(
                sequence=self.sequence,
                source_stamp_ns=0,
                processing_ms=0.0,
                camera_age_ms=None,
                geometry_ms=0.0
            )
            self.publish(result)

    def segment(self,raw):
        if self.segmentationMode == 'neural':
            return self.neural.segment(raw)

        self.updateBlue()
        hsv = cv2.cvtColor(raw,cv2.COLOR_BGR2HSV)
        return cv2.inRange(hsv,self.lowerBlue,self.upperBlue)

    def drawOverlay(self,raw,result):
        frame = raw.copy()
        h,w = frame.shape[:2]

        colors = [
            ('left_m',(255,100,0)),
            ('right_m',(0,165,255)),
            ('path_m',(0,255,0))
        ]

        for name,color in colors:
            p = np.asarray(
                result.get(name,[]),dtype=np.float64
            ).reshape(-1,2)

            if len(p) < 2:
                continue

            if result.get('width_source') == 'inferred':
                missing = (
                    'right_m'
                    if result.get('observed_side') == 'left'
                    else 'left_m'
                )

                if name == missing or name == 'path_m':
                    color = (0,255,255)

            q = cv2.perspectiveTransform(
                p.reshape(-1,1,2),self.inverseH
            ).reshape(-1,2)

            ids = np.flatnonzero(
                np.isfinite(q).all(axis=1) &
                (q[:,0] >= 0) & (q[:,0] < w) &
                (q[:,1] >= 0) & (q[:,1] < h)
            )

            for run in np.split(
                ids,np.flatnonzero(np.diff(ids) != 1)+1
            ):
                if len(run) >= 2:
                    cv2.polylines(
                        frame,
                        [q[run].round().astype(np.int32)],
                        False,color,2,cv2.LINE_AA
                    )

        frame = cv2.copyMakeBorder(
            frame,136,0,0,0,
            cv2.BORDER_CONSTANT,value=(20,20,20)
        )

        if result['valid']:
            label = f"{result['state']} | {result['width_source']}"
            color = (
                (0,255,0)
                if result['width_source'] == 'measured'
                else (0,255,255)
            )
        else:
            label = result['reason']
            color = (0,0,255)

        age = result.get('camera_age_ms')
        ageText = f'{age:.0f} ms' if age is not None else 'Missing'

        probabilities = result.get('probabilities',[0,0,0])
        probabilityText = ' / '.join(
            f'{p:.2f}' for p in probabilities
        )

        lines = [
            (label,color),
            (f"Confidence: {result['confidence']:.2f}",(255,255,255)),
            (f"Processing: {result.get('processing_ms',0):.0f} ms",(255,255,255)),
            (f"Geometry: {result.get('geometry_ms',0):.0f} ms",(255,255,255)),
            (f'Camera age: {ageText}',(255,255,255)),
            ('S/L/R: '+probabilityText,(255,255,255))
        ]

        for i,(text,c) in enumerate(lines):
            cv2.putText(
                frame,text,(6,20+22*i),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,c,1,cv2.LINE_AA
            )

        return frame

    def publishDebug(self,raw,mask,result,header):
        now = time.monotonic()

        # Publish mask only when required
        if (mask is not None and
            self.maskPub.get_subscription_count() > 0 and
            now-self.lastMask >= self.debugInterval):
            try:
                image = self.bridge.cv2_to_imgmsg(mask,'mono8')
                image.header = header
                self.maskPub.publish(image)
                self.lastMask = now
            except Exception as error:
                self.get_logger().warning(str(error))

        # Generate overlay only when required
        if (raw is not None and
            self.overlayPub.get_subscription_count() > 0 and
            now-self.lastOverlay >= self.debugInterval):
            try:
                overlay = self.drawOverlay(raw,result)
                image = self.bridge.cv2_to_imgmsg(overlay,'bgr8')
                image.header = header
                self.overlayPub.publish(image)
                self.lastOverlay = now
            except Exception as error:
                self.get_logger().warning(str(error))

    def callback(self,msg):
        now = time.monotonic()
        self.lastFrame = now

        if now-self.lastProcess < self.interval:
            return

        self.lastProcess = now
        self.sequence += 1

        start = time.perf_counter()
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        receiveAge = self.cameraAge(stamp)

        raw = None
        mask = None
        segmentationMs = 0.0
        geometryMs = 0.0
        warpMs = 0.0

        try:
            # Reject outdated frames before image conversion
            if receiveAge is None:
                result = self.detector.lost('Missing camera timestamp')

            elif not 0 <= receiveAge <= MAX_AGE:
                result = self.detector.lost('Stale camera')

            else:
                raw = self.bridge.imgmsg_to_cv2(msg,'bgr8')

                if raw.shape[:2] != (
                    CAMERA['height'],CAMERA['width']
                ):
                    raise ValueError(
                        'Camera resolution differs from calibration'
                    )

                # Segment blue or white tape
                t = time.perf_counter()
                rawMask = self.segment(raw)
                segmentationMs = (time.perf_counter()-t)*1000

                # Transform to ground coordinates
                t = time.perf_counter()
                mask = self.birdseye.transform(
                    rawMask,
                    x_range=(X_MIN,X_MAX),
                    y_range=(Y_MIN,Y_MAX),
                    scale=SCALE
                )

                mask = cv2.threshold(
                    mask,127,255,cv2.THRESH_BINARY
                )[1]
                mask[self.invalidMask] = 0
                warpMs = (time.perf_counter()-t)*1000

                # Lane geometry and previous path hint
                t = time.perf_counter()
                hint = self.localHint(stamp)

                result = self.detector.process(
                    None,
                    self.validMask,
                    hint,
                    neuralMask=mask
                )
                geometryMs = (time.perf_counter()-t)*1000

        except Exception as error:
            self.detector.resetTracking()
            result = self.detector.lost('Processing error')
            self.get_logger().error(str(error))

        # Check freshness after processing
        age = self.cameraAge(stamp)

        if age is None or not 0 <= age <= MAX_AGE:
            self.detector.resetTracking()
            result = self.detector.lost(
                'Missing camera timestamp'
                if age is None else 'Stale camera'
            )

        result.update(
            sequence=self.sequence,
            source_stamp_ns=stamp,
            processing_ms=(time.perf_counter()-start)*1000,
            receive_age_ms=(
                None if receiveAge is None else receiveAge*1000
            ),
            camera_age_ms=None if age is None else age*1000,
            segmentation_ms=segmentationMs,
            geometry_ms=geometryMs,
            warp_ms=warpMs
        )

        # Adaptive processing interval
        if (result['valid'] and
            result['state'] == 'STRAIGHT' and
            result['confidence'] >= 0.85 and
            result['width_source'] == 'measured'):
            self.interval = 0.10
        else:
            self.interval = 0.05

        # Navigation has priority over visualization
        self.publish(result)

        # Optional diagnostic images
        self.publishDebug(raw,mask,result,msg.header)

def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()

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
