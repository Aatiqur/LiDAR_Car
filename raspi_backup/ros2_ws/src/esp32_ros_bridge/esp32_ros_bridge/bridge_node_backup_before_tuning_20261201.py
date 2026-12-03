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

        # ============================================================
        # WHEEL SPEED CONTROL (encoder feedback)
        # ============================================================
        self.METERS_PER_TICK = math.pi * 0.065 / 374.0 * 1.0997
        self.MAX_WHEEL_SPEED = 0.35
        self.MIN_WHEEL_SPEED = 0.01
        self.ARC_INNER_MIN = 0.08
        # All PWM numbers were tuned at 8.4 V. BATTERY_VOLTS rescales them for the pack in use.
        self.BATTERY_VOLTS = 14.0
        self.V_SCALE = 8.4 / self.BATTERY_VOLTS
        self.PWM_BASE = 85.0 * self.V_SCALE
        self.PWM_PER_MPS = 50.0 * self.V_SCALE
        self.KP = 80.0 * self.V_SCALE
        self.KI = 150.0 * self.V_SCALE
        self.I_LIMIT = 35.0 * self.V_SCALE
        self.PWM_LIMIT = int(120 * self.V_SCALE)
        self.PWM_MIN_RUN = int(70 * self.V_SCALE)
        self.PWM_KICK = int(112 * self.V_SCALE)
        self.KICK_TIME = 0.25
        self.STILL_SPEED = 0.02
        self.V_FILTER = 0.5
        self.last_ctl_time = time.monotonic()
        self.reset_control()
        self.last_odom_time = time.monotonic()
        self.odom_v = 0.0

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

        if command != getattr(self, 'last_command', None):
            self.last_command = command
            self.get_logger().info(command.strip())

    def cmd_callback(self, msg):

        self.last_cmd_time = time.monotonic()
        self.motor_stopped = False

        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        if not math.isfinite(linear) or not math.isfinite(angular):

            self.reset_control()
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

        # Closed-loop: only store wheel speed targets. control_step() drives PWM.
        scale = max(abs(left), abs(right)) / self.MAX_WHEEL_SPEED
        if scale > 1.0:
            left /= scale
            right /= scale

        self.target_left = left if abs(left) >= self.MIN_WHEEL_SPEED else 0.0
        self.target_right = right if abs(right) >= self.MIN_WHEEL_SPEED else 0.0

        # A wheel cannot run slower than the minimum PWM allows. In an arc, a small
        # inner wheel target would run far too fast, or backwards, and turn the arc
        # into a spin in place. Hold that wheel still and pivot on it instead.
        small, big = sorted((abs(self.target_left), abs(self.target_right)))
        if small < self.ARC_INNER_MIN and big >= self.ARC_INNER_MIN:
            if abs(self.target_left) < abs(self.target_right):
                self.target_left = 0.0
            else:
                self.target_right = 0.0

        if self.target_left == 0.0 and self.target_right == 0.0:
            self.reset_control()
            self.send_motor(0, 0)

    def reset_control(self):
        self.target_left = 0.0
        self.target_right = 0.0
        self.ctl = {
            'left': {'i': 0.0, 'v': 0.0, 'sign': 0, 'still': 0.0, 'pwm': 0},
            'right': {'i': 0.0, 'v': 0.0, 'sign': 0, 'still': 0.0, 'pwm': 0},
        }

    def wheel_pwm(self, c, target, d_ticks, dt):
        measured = d_ticks * self.METERS_PER_TICK / dt
        c['v'] += self.V_FILTER * (measured - c['v'])

        if target == 0.0:
            c['i'] = 0.0
            c['sign'] = 0
            c['still'] = 0.0
            c['pwm'] = 0
            return 0

        sign = 1 if target > 0 else -1
        if sign != c['sign']:
            c['i'] = 0.0
            c['still'] = 0.0
            c['sign'] = sign

        error = abs(target) - sign * c['v']
        pwm = self.PWM_BASE + self.PWM_PER_MPS * abs(target) + self.KP * error + c['i']

        saturated = pwm >= self.PWM_LIMIT and error > 0
        if not saturated:
            c['i'] = max(-self.I_LIMIT, min(self.I_LIMIT, c['i'] + self.KI * error * dt))

        # Start kick: static friction needs more than running friction.
        if abs(c['v']) < self.STILL_SPEED:
            c['still'] += dt
            if c['still'] < self.KICK_TIME:
                pwm = max(pwm, self.PWM_KICK)
        else:
            c['still'] = 0.0

        pwm = max(self.PWM_MIN_RUN, min(self.PWM_LIMIT, pwm))
        c['pwm'] = int(sign * pwm)
        return c['pwm']

    def control_step(self, d_left, d_right):
        now = time.monotonic()
        dt = now - self.last_ctl_time
        self.last_ctl_time = now

        if dt <= 0.0 or dt > 0.3:
            return

        left_pwm = self.wheel_pwm(self.ctl['left'], self.target_left, d_left, dt)
        right_pwm = self.wheel_pwm(self.ctl['right'], self.target_right, d_right, dt)

        if self.motor_stopped:
            return

        if left_pwm != 0 or right_pwm != 0:
            self.send_motor(left_pwm, right_pwm)

    def watchdog(self):

        elapsed = time.monotonic() - self.last_cmd_time

        if elapsed > 0.5 and not self.motor_stopped:

            self.reset_control()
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
            raw_yaw = yaw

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

        self.control_step(d_left, d_right)

        # Gyro yaw from the ESP32 drifts even at rest (measured 2026-11-11: ~10 deg/min, wheels still).
        # Integrate yaw only while the wheels turn, and learn the drift rate while the robot is still.
        yaw_now = time.monotonic()
        ydt = yaw_now - getattr(self, 'yaw_t', yaw_now)
        self.yaw_t = yaw_now
        if not hasattr(self, 'yaw_out'):
            self.yaw_out, self.yaw_bias, self.still_s = yaw, 0.0, 0.0
        dyaw = math.remainder(yaw - self.prev_yaw, 2 * math.pi)
        moving = d_left != 0 or d_right != 0 or self.target_left != 0.0 or self.target_right != 0.0
        if moving:
            self.still_s = 0.0
            if 0.0 < ydt < 0.3:
                self.yaw_out += dyaw - self.yaw_bias * ydt
        else:
            self.still_s += ydt if 0.0 < ydt < 0.3 else 0.0
            if self.still_s > 1.0 and 0.0 < ydt < 0.3:
                self.yaw_bias += 0.02 * (dyaw / ydt - self.yaw_bias)
        self.yaw_out = math.remainder(self.yaw_out, 2 * math.pi)
        yaw = self.yaw_out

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

        # Measured velocities: controllers and the smoother use these as feedback.
        odom_now = time.monotonic()
        odom_dt = odom_now - self.last_odom_time
        self.last_odom_time = odom_now
        if 0.0 < odom_dt < 0.3:
            self.odom_v += 0.5 * (delta / odom_dt - self.odom_v)
        odom.twist.twist.linear.x = self.odom_v
        odom.twist.twist.angular.z = gz - getattr(self, 'yaw_bias', 0.0) if (d_left or d_right or self.target_left or self.target_right) else 0.0

        self.odom_pub.publish(odom)

        self.prev_distance = distance
        self.prev_yaw = raw_yaw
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
