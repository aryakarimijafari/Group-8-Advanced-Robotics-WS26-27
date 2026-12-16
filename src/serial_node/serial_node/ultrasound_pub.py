import time
import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool


class UltrasoundNode(Node):
    def __init__(self):
        super().__init__('ultrasound_node')
        self.declare_parameter('port', '/dev/ttyACM1')
        self.serial_port = serial.Serial(
            self.get_parameter('port').value, 9600, timeout=0, write_timeout=0.2
        )

        self.publisher_ = self.create_publisher(String, '/ultrasound_topic', 10)
        self.obstaclePublisher = self.create_publisher(Bool, '/obstacle_detected', 1)

        self.buffer = b''
        self.started = False
        self.bootDeadline = time.monotonic() + 2.0
        self.obstacleDetected = True
        self.clearCount = 0

        self.timer = self.create_timer(0.02, self.timer_callback)
        self.keepaliveTimer = self.create_timer(0.10, self.publishState)
        self.publishState()
        self.get_logger().info('Ultrasound node ready on ' + self.get_parameter('port').value)

    def publishState(self):
        self.obstaclePublisher.publish(Bool(data=self.obstacleDetected))

    def setObstacle(self, state, reason):
        if state:
            self.clearCount = 0
        if self.obstacleDetected != state:
            self.obstacleDetected = state
            self.get_logger().info(('HOLD: ' if state else 'CLEAR: ') + reason)
            self.publishState()

    def processMeasurement(self, line):
        parts = line.split(',')
        if len(parts) != 6:
            return

        result = parts[5].strip()
        if result not in ('NEAR', 'CLEAR', 'BETWEEN'):
            return

        self.publisher_.publish(String(data=','.join(parts[:5])))

        if result == 'NEAR':
            self.setObstacle(True, 'Obstacle detected')
        elif result == 'CLEAR':
            self.clearCount += 1
            if self.clearCount >= 3:
                self.setObstacle(False, 'Path clear')
        else:
            self.clearCount = 0

    def timer_callback(self):
        try:
            if not self.started:
                if time.monotonic() < self.bootDeadline:
                    return
                self.serial_port.reset_input_buffer()
                self.serial_port.write(b'a')
                self.started = True
                self.get_logger().info('Ultrasound sweep started')
                return

            waiting = self.serial_port.in_waiting
            if not waiting:
                return

            self.buffer += self.serial_port.read(waiting)
            while b'\n' in self.buffer:
                line, self.buffer = self.buffer.split(b'\n', 1)
                line = line.decode('ascii', errors='replace').strip()
                if line:
                    self.processMeasurement(line)
        except serial.SerialException as error:
            self.setObstacle(True, 'Serial error')
            self.get_logger().error(str(error))
            self.timer.cancel()

    def destroy_node(self):
        self.setObstacle(True, 'Shutdown')
        if self.serial_port.is_open:
            try:
                self.serial_port.write(b's')
            except serial.SerialException:
                pass
            finally:
                self.serial_port.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UltrasoundNode()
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
