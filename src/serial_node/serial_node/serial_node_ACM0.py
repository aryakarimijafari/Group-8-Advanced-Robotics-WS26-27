<<<<<<< HEAD

=======
>>>>>>> Racetrack-Laboratory
import csv
import json
import math
import os
<<<<<<< HEAD
=======
import threading
>>>>>>> Racetrack-Laboratory
import time
from datetime import datetime
import serial
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String, Empty, Bool
from sensor_msgs.msg import JointState

FAULT = 'D,0,0,0,0,0,0,0,0\n'
HOLD = 'D,0,0,0,4,0,0,0,0\n'

def visionPacket(data,now_ns):
    rawMode = data.get('mode',0)

    if isinstance(rawMode,bool) or rawMode not in (0,1,2,3,4):
        return FAULT

    mode = int(rawMode)

    if data.get('valid') is not True:
        return HOLD if mode==4 else FAULT

    if mode not in (1,2,3):
        return FAULT

    stamp = int(data['source_stamp_ns'])
    maxAge = float(data['frame_age_s'])

    if not math.isfinite(maxAge) or maxAge<=0:
        return FAULT

    if not stamp or not 0<=(now_ns-stamp)/1e9<=maxAge:
        return HOLD

    omega,v,diameter,base,signL,signR = (float(data[k]) for k in (
        'angular_velocity_deg_s','linear_velocity_mps',
        'wheel_diameter_m','wheel_base_m',
        'encoder_sign_left','encoder_sign_right'
    ))

    if not all(math.isfinite(x) for x in
               (omega,v,diameter,base,signL,signR)):
        return FAULT

    if v<=0 or diameter<=0 or base<=0:
        return FAULT

    if signL not in (-1,1) or signR not in (-1,1):
        return FAULT

    return (f'D,1,{omega:.8g},{v:.8g},{mode},'
            f'{diameter:.8g},{base:.8g},{int(signL)},{int(signR)}\n')

def parseEncoder(line):
    tag,raw,right,left,state = line.split(',')
    raw,right,left = int(raw),float(right),float(left)

    if tag!='#ENC' or not 0<=raw<2**32 or state not in ('STOPPED','RUNNING','HOLD'):
        raise ValueError('Invalid encoder packet')

    if not math.isfinite(right) or not math.isfinite(left):
        raise ValueError('Invalid encoder values')

    return raw,right,left,state

class SerialNodeACM0(Node):
    def __init__(self):
        super().__init__('serial_node')

<<<<<<< HEAD
        self.declare_parameter('port','/dev/ttyACM0')
=======
        self.declare_parameter('port','/dev/serial/by-id/usb-Arduino_Nano_33_BLE_DF2751624D5A1E51-if00')
>>>>>>> Racetrack-Laboratory
        self.declare_parameter('use_ultrasound',True,ParameterDescriptor(read_only=True))
        self.declare_parameter('log_csv',False)

        self.useUltrasound = self.get_parameter('use_ultrasound').value

<<<<<<< HEAD
        self.serial_port = serial.Serial(
            self.get_parameter('port').value,
            115200,timeout=0,write_timeout=.05
=======
        # Reads block for at most 50 ms in the reader thread; writes come from the
        # ROS callbacks and the reader thread, so they are serialised by self.lock.
        self.serial_port = serial.Serial(
            self.get_parameter('port').value,
            115200,timeout=.05,write_timeout=.05
>>>>>>> Racetrack-Laboratory
        )
        self.lock = threading.RLock()

        time.sleep(2)
        self.serial_port.reset_input_buffer()
        self.serial_buffer = b''

        self.pendingStart = None
        self.write('s')

        self.lastRaw = None
        self.lastEncoderStamp = 0
        self.lastReadError = False
        self.startDeadline = 0.
        self.lastStartAttempt = -math.inf
        self.lastVisionState = None
        self.row_count = 0

        self.csv_filename = os.path.expanduser('~/Test_direct_velocity.csv')

        self.csv_file = open(
            self.csv_filename,'a',newline=''
        ) if self.get_parameter('log_csv').value else None

        self.csv_writer = csv.writer(self.csv_file) if self.csv_file else None

        if self.csv_file and os.path.getsize(self.csv_filename)==0:
            self.csv_writer.writerow([
                'timestamp','distanceRight','distanceLeft'
            ])
            self.csv_file.flush()

        self.encoderPub = self.create_publisher(
            JointState,'/race/wheel_feedback',10)

        self.encoderResetPub = self.create_publisher(
            Empty,'/race/odom_reset',10)

        self.statusPub = self.create_publisher(
            String,'/race/serial_status',10)

        self.create_subscription(
            String,'Group08_serial_ACM0',self.command_callback,10)

        self.create_subscription(
            String,'/vision/steering',self.vision_callback,1)

        # Ultrasound
        self.obstacleDetected = True
        self.lastObstacleTime = None
        self.obstacleTimeout = .5

        if self.useUltrasound:
            self.create_subscription(
                Bool,'/obstacle_detected',self.obstacle_callback,1)

        self.obstacleTimer = self.create_timer(.1,self.sendObstacleState)
        self.sendObstacleState()

<<<<<<< HEAD
        self.timer = self.create_timer(.01,self.read_serial_data)
=======
        # A reader thread waits for serial bytes instead of polling the port at
        # 100 Hz with a ROS timer, which used a lot of CPU on the Raspberry Pi.
        self.running = True
        self.reader = threading.Thread(target=self.readLoop,name='serial_reader',daemon=True)
        self.reader.start()
>>>>>>> Racetrack-Laboratory

        self.get_logger().info(
            f'Serial bridge ready at 115200 baud; ultrasound={self.useUltrasound}')

    def write(self,packet):
<<<<<<< HEAD
        try:
            self.serial_port.write(packet.encode('ascii'))
            return True

        except (serial.SerialException,UnicodeError) as error:
            self.pendingStart = None
            self.get_logger().error(str(error),throttle_duration_sec=2.)
            return False

    def command_callback(self,msg):
=======
        with self.lock:
            try:
                self.serial_port.write(packet.encode('ascii'))
                return True

            except (serial.SerialException,UnicodeError) as error:
                self.pendingStart = None
                self.get_logger().error(str(error),throttle_duration_sec=2.)
                return False

    def command_callback(self,msg):
        with self.lock:
            self.handleCommand(msg)

    def handleCommand(self,msg):
>>>>>>> Racetrack-Laboratory
        command = msg.data.strip()

        if command=='s':
            self.pendingStart = None
            self.write('s')

        elif command in ('a','b'):
            self.pendingStart = command
            self.startDeadline = time.monotonic()+3.
            self.lastStartAttempt = -math.inf

            self.get_logger().info(
                'Start requested: waiting for fresh lane command')

        else:
            self.get_logger().warning('Unsupported manual command')

    def vision_callback(self,msg):
<<<<<<< HEAD
=======
        with self.lock:
            self.handleVision(msg)

    def handleVision(self,msg):
>>>>>>> Racetrack-Laboratory
        try:
            packet = visionPacket(
                json.loads(msg.data),
                self.get_clock().now().nanoseconds
            )
<<<<<<< HEAD

        except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
            packet = FAULT

        fields = packet.strip().split(',')
        state = (fields[1],fields[4])

        if state!=self.lastVisionState:
            self.get_logger().info('Vision: '+packet.strip())
            self.lastVisionState = state

        now = time.monotonic()

        if self.pendingStart is not None and now>self.startDeadline:
            self.pendingStart = None
            self.get_logger().warning('Start request expired')

        if (
            self.pendingStart is not None and
            fields[1]=='1' and
            fields[4] in ('1','2') and
            now-self.lastStartAttempt>=.20
        ):
            self.sendObstacleState()

            if self.pendingStart is not None and self.write(packet):
                self.write(self.pendingStart)
                self.lastStartAttempt = now

        else:
            self.write(packet)

    def obstacle_callback(self,msg):
        self.obstacleDetected = msg.data
        self.lastObstacleTime = time.monotonic()
        self.sendObstacleState()

    def sendObstacleState(self):
        if self.pendingStart is not None and time.monotonic()>self.startDeadline:
            self.pendingStart = None
            self.get_logger().warning('Start request expired')

        if not self.useUltrasound:
            self.write('O,0\n')
            return

        stale = (
            self.lastObstacleTime is None or
            time.monotonic()-self.lastObstacleTime>self.obstacleTimeout
        )

        blocked = self.obstacleDetected or stale
        self.write(f'O,{int(blocked)}\n')

    def resetEncoder(self,reason):
        self.pendingStart = None
        self.lastRaw = None
        self.lastEncoderStamp = 0

        self.encoderResetPub.publish(Empty())
        self.write(FAULT)

        self.get_logger().warning(
            reason,throttle_duration_sec=1.)

    def publishEncoder(self,sample,rosReceipt):
        raw,right,left,state = sample

        if self.lastRaw is not None:
            dt = (raw-self.lastRaw)&0xffffffff

            if dt==0:
                return

            if dt>=2**31:
                self.resetEncoder('Arduino uptime reset')

        if rosReceipt<=self.lastEncoderStamp:
            return

        self.lastRaw = raw
        self.lastEncoderStamp = rosReceipt

        msg = JointState()
        msg.header.stamp.sec = rosReceipt//10**9
        msg.header.stamp.nanosec = rosReceipt%10**9
        msg.header.frame_id = 'base_link'
        msg.name = ['left_wheel','right_wheel']
        msg.position = [math.radians(left),math.radians(right)]

        self.encoderPub.publish(msg)

        self.statusPub.publish(String(data=json.dumps(dict(
            state=state,
            source_stamp_ns=rosReceipt
        ))))

        if state=='RUNNING' and self.pendingStart is not None:
            self.pendingStart = None

    def read_serial_data(self):
        try:
            waiting = self.serial_port.in_waiting

            if not waiting:
                return

            self.serial_buffer += self.serial_port.read(waiting)
=======

        except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
            packet = FAULT

        fields = packet.strip().split(',')
        state = (fields[1],fields[4])

        if state!=self.lastVisionState:
            self.get_logger().info('Vision: '+packet.strip())
            self.lastVisionState = state

        now = time.monotonic()

        if self.pendingStart is not None and now>self.startDeadline:
            self.pendingStart = None
            self.get_logger().warning('Start request expired')

        if (
            self.pendingStart is not None and
            fields[1]=='1' and
            fields[4] in ('1','2') and
            now-self.lastStartAttempt>=.20
        ):
            self.sendObstacleState()

            if self.pendingStart is not None and self.write(packet):
                self.write(self.pendingStart)
                self.lastStartAttempt = now

        else:
            self.write(packet)

    def obstacle_callback(self,msg):
        with self.lock:
            self.obstacleDetected = msg.data
            self.lastObstacleTime = time.monotonic()
            self.sendObstacleState()

    def sendObstacleState(self):
        with self.lock:
            self.sendObstacleStateLocked()

    def sendObstacleStateLocked(self):
        if self.pendingStart is not None and time.monotonic()>self.startDeadline:
            self.pendingStart = None
            self.get_logger().warning('Start request expired')

        if not self.useUltrasound:
            self.write('O,0\n')
            return

        stale = (
            self.lastObstacleTime is None or
            time.monotonic()-self.lastObstacleTime>self.obstacleTimeout
        )

        blocked = self.obstacleDetected or stale
        self.write(f'O,{int(blocked)}\n')

    def resetEncoder(self,reason):
        self.pendingStart = None
        self.lastRaw = None
        self.lastEncoderStamp = 0

        self.encoderResetPub.publish(Empty())
        self.write(FAULT)

        self.get_logger().warning(
            reason,throttle_duration_sec=1.)

    def publishEncoder(self,sample,rosReceipt):
        raw,right,left,state = sample

        if self.lastRaw is not None:
            dt = (raw-self.lastRaw)&0xffffffff

            if dt==0:
                return

            if dt>=2**31:
                self.resetEncoder('Arduino uptime reset')

        if rosReceipt<=self.lastEncoderStamp:
            return

        self.lastRaw = raw
        self.lastEncoderStamp = rosReceipt

        msg = JointState()
        msg.header.stamp.sec = rosReceipt//10**9
        msg.header.stamp.nanosec = rosReceipt%10**9
        msg.header.frame_id = 'base_link'
        msg.name = ['left_wheel','right_wheel']
        msg.position = [math.radians(left),math.radians(right)]

        self.encoderPub.publish(msg)

        self.statusPub.publish(String(data=json.dumps(dict(
            state=state,
            source_stamp_ns=rosReceipt
        ))))

        if state=='RUNNING' and self.pendingStart is not None:
            self.pendingStart = None

    def readLoop(self):
        """Reader thread: wait for bytes, then handle them under the lock."""
        while self.running:
            try:
                data = self.serial_port.read(max(1,self.serial_port.in_waiting))

            except (serial.SerialException,OSError,TypeError) as error:
                if not self.running:
                    break
                with self.lock:
                    if not self.lastReadError:
                        self.lastReadError = True
                        self.resetEncoder(str(error))
                time.sleep(.1)
                continue

            if data:
                with self.lock:
                    self.read_serial_data(data)

    def read_serial_data(self,data):
        try:
            self.serial_buffer += data
>>>>>>> Racetrack-Laboratory
            rosReceipt = self.get_clock().now().nanoseconds
            self.lastReadError = False

            if len(self.serial_buffer)>8192:
                self.serial_buffer = b''
                self.get_logger().warning(
                    'Serial backlog discarded',
                    throttle_duration_sec=2.
                )
                return

            encoder = []

            while b'\n' in self.serial_buffer:
                line,self.serial_buffer = self.serial_buffer.split(b'\n',1)

                line = line.decode(
                    'utf-8',errors='replace').strip().strip('[]')

                if not line:
                    continue

                if '#ENC,' in line:
                    try:
                        encoder.append(
                            parseEncoder(line[line.rfind('#ENC,'):]))

                    except ValueError:
                        self.get_logger().warning(
                            'Malformed encoder sample ignored',
                            throttle_duration_sec=2.
                        )

                    continue

                if line=='#ODOM_RESET':
                    encoder.clear()
                    self.resetEncoder('Arduino odometry discontinuity')
                    continue

                if line.startswith('#'):
                    if line=='#START':
                        self.pendingStart = None

                    elif line.startswith('#ERROR') or line=='#STOP':
                        self.pendingStart = None

                    # Display all diagnostics, including #VEL
                    self.get_logger().info(line)
                    continue

                try:
                    values = [float(v.strip()) for v in line.split(',')]

                    if len(values)!=8 or not all(math.isfinite(v) for v in values):
                        continue

                except ValueError:
                    continue

                if self.csv_writer is None:
                    continue

                self.csv_writer.writerow([
                    datetime.now().isoformat(timespec='milliseconds')
                ]+values[6:8])

                self.row_count += 1

                if self.row_count%20==0:
                    self.csv_file.flush()

            if encoder:
                self.publishEncoder(encoder[-1],rosReceipt)

        except serial.SerialException as error:
            if not self.lastReadError:
                self.lastReadError = True
                self.resetEncoder(str(error))

    def destroy_node(self):
<<<<<<< HEAD
=======
        self.running = False
        self.reader.join(.5)

>>>>>>> Racetrack-Laboratory
        if self.serial_port.is_open:
            self.write('O,1\n')
            self.write('s')
            self.serial_port.close()

        if self.csv_file:
            self.csv_file.flush()
            self.csv_file.close()

        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SerialNodeACM0()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()
