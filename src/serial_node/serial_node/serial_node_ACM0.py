
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu
import serial
import csv
import os
import time
import math
from datetime import datetime


class SerialNodeACM0(Node):

    def __init__(self):
        super().__init__('serial_node')

        self.serial_port = serial.Serial(
            '/dev/ttyACM0',
            9600,
            timeout=0,
            write_timeout=1
        )

        time.sleep(2)
        self.serial_port.reset_input_buffer()
        self.serial_buffer = b''

        self.csv_filename = os.path.expanduser(
            '~/odometry_data.csv'
        )

        self.csv_file = open(
            self.csv_filename, 'a', newline=''
        )

        self.csv_writer = csv.writer(self.csv_file)

        if os.path.getsize(self.csv_filename) == 0:
            self.csv_writer.writerow([
                'timestamp',
                'thetaRight',
                'thetaLeft',
                'deltaThetaRight',
                'deltaThetaLeft',
                'totalThetaRight',
                'totalThetaLeft',
                'distanceRight',
                'distanceLeft'
            ])
            self.csv_file.flush()

        self.subscription = self.create_subscription(
            String,
            'Group08_serial_ACM0',
            self.command_callback,
            10
        )

        # BNO055 IMU subscription
        self.imu_subscription = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu_callback,
            10
        )

        self.last_imu_send_time = 0.0
        self.imu_send_interval = 0.05

        self.timer = self.create_timer(
            0.01,
            self.read_serial_data
        )

        self.get_logger().info(
            f'Logging odometry to {self.csv_filename}'
        )
        self.get_logger().info(
            'IMU forwarding enabled at 20 Hz'
        )

    def command_callback(self, msg):
        try:
            self.serial_port.write(msg.data.encode('utf-8'))
            self.get_logger().info(f'Sent: {msg.data}')

        except serial.SerialException as error:
            self.get_logger().error(str(error))

    def imu_callback(self, msg):
        now = time.monotonic()

        if now - self.last_imu_send_time < self.imu_send_interval:
            return

        q = msg.orientation

        # Quaternion to yaw (degrees)
        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        yaw = math.degrees(
            math.atan2(siny_cosp, cosy_cosp)
        )

        # Gyroscope Z: rad/s to deg/s
        gyro_z = math.degrees(
            msg.angular_velocity.z
        )

        if not math.isfinite(yaw) or not math.isfinite(gyro_z):
            return

        # Arduino packet: I,yaw,gyroZ
        packet = f'I,{yaw:.2f},{gyro_z:.2f}\n'

        try:
            self.serial_port.write(
                packet.encode('ascii')
            )
            self.last_imu_send_time = now
           # self.get_logger().info(f'IMU sent to Arduino: {packet.strip()}')

        except serial.SerialException as error:
            self.get_logger().error(
                f'IMU serial error: {error}'
            )

    def read_serial_data(self):
        try:
            incoming = self.serial_port.read(
                self.serial_port.in_waiting
            )

            if not incoming:
                return

            self.serial_buffer += incoming

            while b'\n' in self.serial_buffer:
                line, self.serial_buffer = (
                    self.serial_buffer.split(b'\n', 1)
                )

                line = line.decode(
                    'utf-8', errors='replace'
                ).strip().strip('[]')

                if not line:
                    continue

                # Arduino diagnostic messages
                if line.startswith('#'):
                    self.get_logger().info(line)
                    continue

                values = line.split(',')

                if len(values) != 8:
                    self.get_logger().warning(
                        f'Invalid data: {line}'
                    )
                    continue

                try:
                    measurements = [
                        float(value.strip()) for value in values
                    ]

                    if not all(
                        math.isfinite(value) for value in measurements
                    ):
                        raise ValueError('Non-finite odometry value')

                except ValueError:
                    self.get_logger().warning(
                        f'Invalid numbers: {line}'
                    )
                    continue

                timestamp = datetime.now().isoformat(
                    timespec='milliseconds'
                )

                self.csv_writer.writerow(
                    [timestamp] + measurements
                )

                self.csv_file.flush()

                self.get_logger().info(
                    f'Saved: {measurements}'
                )

        except serial.SerialException as error:
            self.get_logger().error(str(error))

    def destroy_node(self):
        if hasattr(self, 'csv_file'):
            self.csv_file.close()

        if hasattr(self, 'serial_port') and self.serial_port.is_open:
            self.serial_port.close()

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


if __name__ == '__main__':
    main()

