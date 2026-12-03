import math
import time
import serial

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Int64MultiArray
from geometry_msgs.msg import Quaternion, Twist


class ESP32ROSBridge(Node):

    def __init__(self):

        super().__init__('esp32_ros_bridge')

        # ============================================================
        # ESP32 SERIAL - SINGLE OWNER
        # ============================================================

        self.port = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        self.baud = 115200

        # Set control lines before open: do not hold ESP32 in reset.
        self.ser = serial.Serial(port=None, baudrate=self.baud,
                                 timeout=0.1, write_timeout=0.2)
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.port = self.port
        self.ser.open()

        self.get_logger().info(
            f'Connected to ESP32: {self.port}'
        )

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.imu_pub = self.create_publisher(
            Imu,
            '/imu',
            20
        )

        self.encoder_pub = self.create_publisher(
            Int64MultiArray,
            '/encoder',
            20
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            20
        )

        # ============================================================
        # CMD_VEL SUBSCRIBER
        # ============================================================

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        # ============================================================
        # ODOM VARIABLES
        # ============================================================

        self.x = 0.0
        self.y = 0.0

        self.prev_distance = 0.0
        self.prev_yaw = 0.0
        self.first = True

        # ============================================================
        # MOTOR WATCHDOG
        # ============================================================

        self.last_cmd_time = time.monotonic()
        self.motor_stopped = True

        # Read ESP32 sensor packets
        self.serial_timer = self.create_timer(
            0.005,
            self.read_serial
        )

        # Motor safety watchdog
        self.watchdog_timer = self.create_timer(
            0.1,
            self.watchdog
        )

        self.get_logger().info(
            'Single-serial bridge ready: sensors + motor control'
        )

    # ================================================================
    # QUATERNION
    # ================================================================

    def yaw_to_quaternion(self, yaw):

        q = Quaternion()

        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)

        return q

    # ================================================================
    # MOTOR CONTROL
    # ================================================================

    def send_motor(self, left, right):

        command = f"MOTOR,{left},{right}\n"

        try:
            self.ser.write(command.encode())

        except Exception as e:
            self.get_logger().error(
                f'Motor serial write error: {e}'
            )
            return

        self.get_logger().info(
            command.strip()
        )

    def cmd_callback(self, msg):

        self.last_cmd_time = time.monotonic()
        self.motor_stopped = False

        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        if not math.isfinite(linear) or not math.isfinite(angular):

            self.send_motor(0, 0)
            self.motor_stopped = True

            self.get_logger().warning(
                'Rejected nonfinite velocity command'
            )

            return

        # Current tested limits
        linear = max(-0.8, min(0.8, linear))
        angular = max(-5.0, min(5.0, angular))

        # Distance between wheel center lines
        wheel_base = 0.232

        # Differential drive kinematics
        left = linear - angular * wheel_base / 2.0
        right = linear + angular * wheel_base / 2.0

        MAX_PWM = 120
        MAX_SPEED = 0.5
        MIN_PWM = 95
        VELOCITY_DEADBAND = 0.005

        def velocity_to_pwm(v):
            if abs(v) < VELOCITY_DEADBAND:
                return 0

            ratio = min(abs(v) / MAX_SPEED, 1.0)
            pwm = MIN_PWM + ratio * (MAX_PWM - MIN_PWM)

            return int(math.copysign(pwm, v))

        left_pwm = velocity_to_pwm(left)
        right_pwm = velocity_to_pwm(right)

        # Extra static-friction compensation for in-place rotation.
        # Forward/arc motion keeps the normal MIN_PWM behavior.
        TURN_MIN_PWM = 115

        if abs(linear) < 0.02 and abs(angular) > 0.05:
            if left_pwm != 0:
                left_pwm = int(math.copysign(
                    max(abs(left_pwm), TURN_MIN_PWM),
                    left_pwm
                ))

            if right_pwm != 0:
                right_pwm = int(math.copysign(
                    max(abs(right_pwm), TURN_MIN_PWM),
                    right_pwm
                ))

        self.send_motor(
            left_pwm,
            right_pwm
        )

    def watchdog(self):

        elapsed = time.monotonic() - self.last_cmd_time

        if elapsed > 0.5 and not self.motor_stopped:

            self.send_motor(0, 0)

            self.motor_stopped = True

    # ================================================================
    # SERIAL SENSOR READING
    # ================================================================

    def read_serial(self):

        try:

            while self.ser.in_waiting:

                line = (
                    self.ser.readline()
                    .decode(
                        'utf-8',
                        errors='ignore'
                    )
                    .strip()
                )

                if line.startswith("ROS,"):

                    self.process_packet(line)

        except Exception as e:

            self.get_logger().error(
                f"Serial error: {e}"
            )

    # ================================================================
    # ESP32 SENSOR PACKET
    # ================================================================

    def process_packet(self, line):

        data = line.split(',')

        if len(data) != 16:
            return

        try:

            left_ticks = int(data[2])
            right_ticks = int(data[3])

            ax = float(data[4])
            ay = float(data[5])
            az = float(data[6])

            gx = math.radians(float(data[7]))
            gy = math.radians(float(data[8]))
            gz = math.radians(float(data[9]))

            yaw = math.radians(float(data[12]))

            distance = float(data[13])
            velocity = float(data[14])

        except (ValueError, IndexError):

            return

        now = self.get_clock().now().to_msg()

        # ============================================================
        # IMU
        # ============================================================

        imu = Imu()

        imu.header.stamp = now
        imu.header.frame_id = "imu_link"

        # ESP32 sends acceleration in g
        # ROS sensor_msgs/Imu expects m/s^2
        imu.linear_acceleration.x = ax * 9.80665
        imu.linear_acceleration.y = ay * 9.80665
        imu.linear_acceleration.z = az * 9.80665

        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz

        imu.orientation = self.yaw_to_quaternion(yaw)

        self.imu_pub.publish(imu)

        # ============================================================
        # ENCODER
        # ============================================================

        enc = Int64MultiArray()

        enc.data = [
            left_ticks,
            right_ticks
        ]

        self.encoder_pub.publish(enc)

        # ============================================================
        # ODOMETRY
        # ============================================================

        if self.first:

            self.prev_distance = distance
            self.prev_yaw = yaw
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.first = False

        ODOM_SCALE = 1.0997  # 2026-11-02: 1.00 m taped hand push = 1665.5 ticks; 70 mm wheel

        # Signed tick odometry. The left encoder counts opposite to forward.
        METERS_PER_TICK = math.pi * 0.065 / 374.0
        LEFT_TICK_SIGN = -1
        RIGHT_TICK_SIGN = 1

        d_left = (left_ticks - self.prev_left_ticks) * LEFT_TICK_SIGN
        d_right = (right_ticks - self.prev_right_ticks) * RIGHT_TICK_SIGN

        delta = 0.5 * (d_left + d_right) * METERS_PER_TICK * ODOM_SCALE

        self.x += delta * math.cos(yaw)
        self.y += delta * math.sin(yaw)

        odom = Odometry()

        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation = (
            self.yaw_to_quaternion(yaw)
        )

        odom.twist.twist.linear.x = velocity * ODOM_SCALE

        self.odom_pub.publish(odom)

        self.prev_distance = distance
        self.prev_yaw = yaw
        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks


def main(args=None):

    rclpy.init(args=args)

    node = ESP32ROSBridge()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        try:
            node.send_motor(0, 0)
        except Exception:
            pass

        node.ser.close()

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
