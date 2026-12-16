import cv2
import numpy as np
from pathlib import Path

<<<<<<< HEAD
CHECKERBOARD = (9, 6)
SQUARE_SIZE = 0.028
CALIBRATION_FILE = Path.home() / 'birdseye_calibration.npz'

class Birdseye:
    def __init__(self, filename=CALIBRATION_FILE):
=======
CHECKERBOARD = (6,9)
SQUARE_SIZE = 0.04
CALIBRATION_FILE = Path.home() / 'birdseye_calibration.npz'

class Birdseye:
    def __init__(self,filename=CALIBRATION_FILE):
>>>>>>> Racetrack-Laboratory
        with np.load(filename) as data:
            self.H = data['H']
            self.image_size = tuple(data['image_size'])
            self.bounds = data['bounds']

<<<<<<< HEAD
    def toGround(self, points):
        points = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(points, self.H).reshape(-1, 2)

    def transform(self, frame, x_range=None, y_range=None, scale=1000):
        if frame.shape[:2][::-1] != self.image_size:
            raise ValueError('Camera resolution differs from calibration')

        xMin, xMax, yMin, yMax = self.bounds

        if x_range is not None:
            xMin, xMax = x_range

        if y_range is not None:
            yMin, yMax = y_range

        if xMax <= xMin or yMax <= yMin or scale <= 0:
            raise ValueError('Invalid ground region')

        width = int(round((yMax - yMin) * scale)) + 1
        height = int(round((xMax - xMin) * scale)) + 1

        groundToImage = np.array([
            [0, -scale, yMax * scale],
            [-scale, 0, xMax * scale],
            [0, 0, 1]
        ], dtype=np.float64)

        return cv2.warpPerspective(frame, groundToImage @ self.H, (width, height))

def calibrate(frame, nearX, leftY):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, CHECKERBOARD, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
=======
    def toGround(self,points):
        points = np.asarray(points,dtype=np.float32).reshape(-1,1,2)
        return cv2.perspectiveTransform(points,self.H).reshape(-1,2)

    def autoBounds(self):
        w,h = self.image_size
        corners = np.array([
            [0,0],
            [w-1,0],
            [w-1,h-1],
            [0,h-1]
        ],dtype=np.float64)

        homogeneous = np.column_stack((corners,np.ones(4)))
        projected = homogeneous @ self.H.T
        denominator = projected[:,2]

        if np.any(np.abs(denominator)<1e-8) or np.min(denominator)*np.max(denominator)<=0:
            raise ValueError('Camera view crosses the ground horizon')

        ground = projected[:,:2]/denominator[:,None]
        xMin,yMin = np.min(ground,axis=0)
        xMax,yMax = np.max(ground,axis=0)

        return (float(xMin),float(xMax)),(float(yMin),float(yMax))

    def transform(self,frame,x_range=None,y_range=None,scale=1000):
        if frame.shape[:2][::-1]!=self.image_size:
            raise ValueError('Camera resolution differs from calibration')

        xMin,xMax,yMin,yMax = self.bounds

        if x_range is not None:
            xMin,xMax = x_range

        if y_range is not None:
            yMin,yMax = y_range

        if xMax<=xMin or yMax<=yMin or scale<=0:
            raise ValueError('Invalid ground region')

        width = int(round((yMax-yMin)*scale))+1
        height = int(round((xMax-xMin)*scale))+1

        groundToImage = np.array([
            [0,-scale,yMax*scale],
            [-scale,0,xMax*scale],
            [0,0,1]
        ],dtype=np.float64)

        return cv2.warpPerspective(frame,groundToImage @ self.H,(width,height))

def calibrate(frame,nearX,leftY):
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    found,corners = cv2.findChessboardCornersSB(
        gray,CHECKERBOARD,
        flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
>>>>>>> Racetrack-Laboratory

    if not found:
        print('Chessboard not detected. Adjust position and try again.')
        return False

<<<<<<< HEAD
    cols, rows = CHECKERBOARD
    grid = corners.reshape(rows, cols, 2)
    selected = []
    preview = frame.copy()

    cv2.drawChessboardCorners(preview, CHECKERBOARD, corners, found)

    candidates = [(0, 0), (0, cols - 1), (rows - 1, 0), (rows - 1, cols - 1)]

    for r, c in candidates:
        point = tuple(grid[r, c].astype(int))
        cv2.circle(preview, point, 7, (0, 0, 255), 2)

    def mouseCallback(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            distances = [np.linalg.norm(grid[r, c] - [x, y]) for r, c in candidates]
            index = int(np.argmin(distances))
            if distances[index] < 25:
                selected[:] = [candidates[index]]

    cv2.namedWindow('Select near-left corner', cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback('Select near-left corner', mouseCallback)

    print('54 internal corners detected')
    print('Click the near-left internal corner')

    while not selected:
        cv2.imshow('Select near-left corner', preview)
        if cv2.waitKey(20) & 0xFF == 27:
            cv2.destroyAllWindows()
            return False

    r, c = selected[0]

    if r != 0:
        grid = grid[::-1]

    if c != 0:
        grid = grid[:, ::-1]

    imagePoints = grid.reshape(-1, 2).astype(np.float32)
=======
    cols,rows = CHECKERBOARD
    grid = corners.reshape(rows,cols,2)
    selected = []
    preview = frame.copy()

    cv2.drawChessboardCorners(preview,CHECKERBOARD,corners,found)

    candidates = [(0,0),(0,cols-1),(rows-1,0),(rows-1,cols-1)]

    for r,c in candidates:
        point = tuple(grid[r,c].astype(int))
        cv2.circle(preview,point,7,(0,0,255),2)

    def mouseCallback(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:
            distances = [np.linalg.norm(grid[r,c]-[x,y]) for r,c in candidates]
            index = int(np.argmin(distances))
            if distances[index]<25:
                selected[:] = [candidates[index]]

    cv2.namedWindow('Select near-left corner',cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback('Select near-left corner',mouseCallback)

    print(f'{cols*rows} internal corners detected')
    print('Click the near-left internal corner')

    while not selected:
        cv2.imshow('Select near-left corner',preview)
        if cv2.waitKey(20)&0xFF==27:
            cv2.destroyAllWindows()
            return False

    r,c = selected[0]

    if r!=0:
        grid = grid[::-1]

    if c!=0:
        grid = grid[:,::-1]

    imagePoints = grid.reshape(-1,2).astype(np.float32)
>>>>>>> Racetrack-Laboratory
    groundPoints = []

    for row in range(rows):
        for col in range(cols):
<<<<<<< HEAD
            x = nearX + row * SQUARE_SIZE
            y = leftY - col * SQUARE_SIZE
            groundPoints.append([x, y])

    groundPoints = np.array(groundPoints, dtype=np.float32)
    H, _ = cv2.findHomography(imagePoints, groundPoints, 0)
=======
            x = nearX+row*SQUARE_SIZE
            y = leftY-col*SQUARE_SIZE
            groundPoints.append([x,y])

    groundPoints = np.array(groundPoints,dtype=np.float32)
    H,_ = cv2.findHomography(imagePoints,groundPoints,0)
>>>>>>> Racetrack-Laboratory

    if H is None or not np.all(np.isfinite(H)):
        print('Homography calculation failed')
        return False

<<<<<<< HEAD
    projected = cv2.perspectiveTransform(imagePoints.reshape(-1, 1, 2), H).reshape(-1, 2)
    errors = np.linalg.norm(projected - groundPoints, axis=1) * 1000
=======
    projected = cv2.perspectiveTransform(
        imagePoints.reshape(-1,1,2),H).reshape(-1,2)

    errors = np.linalg.norm(projected-groundPoints,axis=1)*1000
>>>>>>> Racetrack-Laboratory

    print(f'Mean fitting error: {np.mean(errors):.2f} mm')
    print(f'Maximum fitting error: {np.max(errors):.2f} mm')

    xMin = nearX
<<<<<<< HEAD
    xMax = nearX + (rows - 1) * SQUARE_SIZE
    yMin = leftY - (cols - 1) * SQUARE_SIZE
    yMax = leftY

    bounds = np.array([xMin, xMax, yMin, yMax])
=======
    xMax = nearX+(rows-1)*SQUARE_SIZE
    yMin = leftY-(cols-1)*SQUARE_SIZE
    yMax = leftY

    bounds = np.array([xMin,xMax,yMin,yMax])
>>>>>>> Racetrack-Laboratory
    image_size = np.array(frame.shape[:2][::-1])
    scale = 2000

    groundToImage = np.array([
<<<<<<< HEAD
        [0, -scale, yMax * scale],
        [-scale, 0, xMax * scale],
        [0, 0, 1]
    ], dtype=np.float64)

    width = int(round((yMax - yMin) * scale)) + 1
    height = int(round((xMax - xMin) * scale)) + 1

    bev = cv2.warpPerspective(frame, groundToImage @ H, (width, height))

    cv2.destroyAllWindows()
    cv2.imshow('Birds Eye Calibration', bev)
=======
        [0,-scale,yMax*scale],
        [-scale,0,xMax*scale],
        [0,0,1]
    ],dtype=np.float64)

    width = int(round((yMax-yMin)*scale))+1
    height = int(round((xMax-xMin)*scale))+1

    bev = cv2.warpPerspective(frame,groundToImage @ H,(width,height))

    cv2.destroyAllWindows()
    cv2.imshow('Birds Eye Calibration',bev)
>>>>>>> Racetrack-Laboratory

    print('Check the transformed chessboard')
    print('Press S to save or ESC to cancel')

<<<<<<< HEAD
    key = cv2.waitKey(0) & 0xFF

    if key in (ord('s'), ord('S')):
        np.savez(CALIBRATION_FILE, H=H, image_size=image_size, bounds=bounds)
=======
    key = cv2.waitKey(0)&0xFF

    if key in (ord('s'),ord('S')):
        np.savez(CALIBRATION_FILE,H=H,image_size=image_size,bounds=bounds)
>>>>>>> Racetrack-Laboratory
        print(f'Calibration saved: {CALIBRATION_FILE}')
        print('Homography matrix:')
        print(H)
        print(f'Calibrated X: {xMin:.3f} to {xMax:.3f} m')
        print(f'Calibrated Y: {yMin:.3f} to {yMax:.3f} m')
        cv2.destroyAllWindows()
        return True

    cv2.destroyAllWindows()
    return False

def main():
    import rclpy
    from rclpy.node import Node
<<<<<<< HEAD
    from rclpy.qos import QoSProfile, ReliabilityPolicy
=======
    from rclpy.qos import QoSProfile,ReliabilityPolicy
>>>>>>> Racetrack-Laboratory
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge

    class CalibrationNode(Node):
        def __init__(self):
            super().__init__('birdseye_calibration')
            self.bridge = CvBridge()
            self.frame = None
<<<<<<< HEAD
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscription = self.create_subscription(Image, '/camera_image', self.callback, qos)

        def callback(self, msg):
            self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
=======
            qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscription = self.create_subscription(
                Image,'/camera_image',self.callback,qos)

        def callback(self,msg):
            self.frame = self.bridge.imgmsg_to_cv2(msg,'bgr8')
>>>>>>> Racetrack-Laboratory

    rclpy.init()
    node = CalibrationNode()

    print('Waiting for camera image...')
    print('SPACE = capture image')
    print('ESC = exit')

    try:
        while rclpy.ok():
<<<<<<< HEAD
            rclpy.spin_once(node, timeout_sec=0.05)
=======
            rclpy.spin_once(node,timeout_sec=0.05)
>>>>>>> Racetrack-Laboratory

            if node.frame is None:
                continue

            preview = node.frame.copy()
<<<<<<< HEAD
            cv2.putText(preview, 'SPACE: Capture | ESC: Exit', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.imshow('Camera Calibration', preview)

            key = cv2.waitKey(1) & 0xFF

            if key == 27:
                break

            if key == 32:
                captured = node.frame.copy()
                cv2.imshow('Camera Calibration', captured)
=======
            cv2.putText(preview,'SPACE: Capture | ESC: Exit',
                        (10,25),cv2.FONT_HERSHEY_SIMPLEX,0.6,(0,255,0),2)
            cv2.imshow('Camera Calibration',preview)

            key = cv2.waitKey(1)&0xFF

            if key==27:
                break

            if key==32:
                captured = node.frame.copy()
                cv2.imshow('Camera Calibration',captured)
>>>>>>> Racetrack-Laboratory
                cv2.waitKey(1)

                print('\nImage captured')
                print('Do not move the robot or chessboard')

                try:
<<<<<<< HEAD
                    nearX = float(input('Nearest internal corner distance from axle (cm): ')) / 100
                    leftY = float(input('Near-left internal corner lateral distance (cm): ')) / 100

                    if not np.isfinite(nearX) or not np.isfinite(leftY) or nearX <= 0:
=======
                    nearX = float(input('Nearest internal corner distance from axle (cm): '))/100
                    leftY = float(input('Near-left internal corner lateral distance (cm): '))/100

                    if not np.isfinite(nearX) or not np.isfinite(leftY) or nearX<=0:
>>>>>>> Racetrack-Laboratory
                        raise ValueError

                except ValueError:
                    print('Invalid measurements. Capture again.')
                    continue

<<<<<<< HEAD
                if calibrate(captured, nearX, leftY):
=======
                if calibrate(captured,nearX,leftY):
>>>>>>> Racetrack-Laboratory
                    break

    except KeyboardInterrupt:
        pass

    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

<<<<<<< HEAD
if __name__ == '__main__':
=======
if __name__=='__main__':
>>>>>>> Racetrack-Laboratory
    main()
