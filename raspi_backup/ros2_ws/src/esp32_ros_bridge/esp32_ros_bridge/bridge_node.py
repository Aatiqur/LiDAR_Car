import json
import math
import os
import time
import serial

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Int64MultiArray, String
from geometry_msgs.msg import Quaternion, Twist


IMU_CAL_FILE = os.path.expanduser('~/paper_data/imu_offsets.json')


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

        self.pwm_pub = self.create_publisher(
            Int64MultiArray,
            '/motor_pwm',
            20
        )
        self.last_pwm_lr = [0, 0]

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

        self.tuning_sub = self.create_subscription(
            Float64MultiArray,
            '/motor_tuning',
            self.tuning_callback,
            10
        )

        self.cal_sub = self.create_subscription(
            Float64MultiArray,
            '/imu/calibrate',
            self.calibrate_callback,
            10
        )

        self.cal_pub = self.create_publisher(
            String,
            '/imu/cal_status',
            10
        )

        # ============================================================
        # IMU OFFSETS & 15s CALIBRATION STATE
        # ============================================================
        self.ax_off = 0.0
        self.ay_off = 0.0
        self.az_off = 0.0
        self.gx_off = 0.0
        self.gy_off = 0.0
        self.gz_off = 0.0
        self.yaw_bias = 0.0
        self.cal_active = False
        self.cal_dur = 15.0
        self.cal_t0 = 0.0
        self.cal_last_pub = 0.0
        self.cal_ticks0 = None
        self.cal_acc = [0.0] * 7  # ax, ay, az_err, gx, gy, gz, dyaw_sum
        self.cal_dt_sum = 0.0
        self.cal_n = 0
        self.load_imu_offsets()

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
        self.apply_tuning(battery_volts=14.0)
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

    def apply_tuning(self, battery_volts=None, pwm_min=None, pwm_kick=None, pwm_limit=None):
        """Update PWM limits and voltage scaling live."""
        if battery_volts is not None and battery_volts > 0:
            self.BATTERY_VOLTS = max(5.0, min(20.0, float(battery_volts)))
            self.V_SCALE = 8.4 / self.BATTERY_VOLTS
            self.PWM_BASE = 85.0 * self.V_SCALE
            self.PWM_PER_MPS = 50.0 * self.V_SCALE
            self.KP = 80.0 * self.V_SCALE
            self.KI = 150.0 * self.V_SCALE
            self.I_LIMIT = 35.0 * self.V_SCALE
            self.PWM_LIMIT = int(120 * self.V_SCALE)
            self.PWM_MIN_RUN = int(70 * self.V_SCALE)
            self.PWM_KICK = int(112 * self.V_SCALE)
        if pwm_min is not None and pwm_min > 0:
            self.PWM_MIN_RUN = max(10, min(255, int(pwm_min)))
        if pwm_kick is not None and pwm_kick > 0:
            self.PWM_KICK = max(10, min(255, int(pwm_kick)))
        if pwm_limit is not None and pwm_limit > 0:
            self.PWM_LIMIT = max(20, min(255, int(pwm_limit)))
        if self.PWM_LIMIT < self.PWM_MIN_RUN:
            self.PWM_LIMIT = self.PWM_MIN_RUN
        if self.PWM_KICK > self.PWM_LIMIT:
            self.PWM_KICK = self.PWM_LIMIT
        self.PWM_BASE = max(self.PWM_BASE, float(self.PWM_MIN_RUN))

    def load_imu_offsets(self):
        try:
            with open(IMU_CAL_FILE) as f:
                d = json.load(f)
            self.ax_off = float(d.get('ax_off_g', 0.0))
            self.ay_off = float(d.get('ay_off_g', 0.0))
            self.az_off = float(d.get('az_off_g', 0.0))
            self.gx_off = float(d.get('gx_off_rad_s', 0.0))
            self.gy_off = float(d.get('gy_off_rad_s', 0.0))
            self.gz_off = float(d.get('gz_off_rad_s', 0.0))
            self.yaw_bias = float(d.get('yaw_bias_rad_s', 0.0))
            self.get_logger().info(
                f'Loaded IMU offsets: gz_off={math.degrees(self.gz_off):+.3f} deg/s, '
                f'yaw_drift={math.degrees(self.yaw_bias)*60:+.2f} deg/min'
            )
            self.publish_cal_status(active=False, remaining_s=0.0, progress=100,
                                    message='Loaded saved IMU offsets.', offsets=d)
        except (OSError, ValueError, TypeError):
            pass

    def save_imu_offsets(self, d):
        try:
            os.makedirs(os.path.dirname(IMU_CAL_FILE), exist_ok=True)
            tmp = IMU_CAL_FILE + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(d, f)
            os.replace(tmp, IMU_CAL_FILE)
        except OSError as e:
            self.get_logger().error(f'Failed to save IMU offsets: {e}')

    def publish_cal_status(self, **kw):
        msg = String()
        msg.data = json.dumps(kw)
        self.cal_pub.publish(msg)

    def calibrate_callback(self, msg):
        data = list(msg.data)
        dur = float(data[0]) if len(data) > 0 and data[0] > 0 else 15.0
        dur = max(3.0, min(60.0, dur))
        self.reset_control()
        self.send_motor(0, 0)
        self.motor_stopped = True
        self.cal_active = True
        self.cal_dur = dur
        self.cal_t0 = time.monotonic()
        self.cal_last_pub = 0.0
        self.cal_ticks0 = (
            getattr(self, 'prev_left_ticks', None),
            getattr(self, 'prev_right_ticks', None),
        )
        self.cal_acc = [0.0] * 7
        self.cal_dt_sum = 0.0
        self.cal_n = 0
        self.get_logger().info(f'Starting {dur:.0f}s stationary IMU calibration — keep robot still.')
        self.publish_cal_status(
            active=True, remaining_s=round(dur, 1), progress=0,
            message=f'Calibrating IMU ({dur:.0f}s)... keep robot completely still.'
        )

    def tuning_callback(self, msg):
        data = list(msg.data)
        bv = data[0] if len(data) > 0 and data[0] > 0 else None
        pmin = data[1] if len(data) > 1 and data[1] > 0 else None
        pkick = data[2] if len(data) > 2 and data[2] > 0 else None
        plim = data[3] if len(data) > 3 and data[3] > 0 else None
        self.apply_tuning(battery_volts=bv, pwm_min=pmin, pwm_kick=pkick, pwm_limit=plim)
        self.get_logger().info(
            f'Motor tuning updated: V={self.BATTERY_VOLTS:.1f} min={self.PWM_MIN_RUN} kick={self.PWM_KICK} limit={self.PWM_LIMIT}'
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
            self.last_pwm_lr = [int(left), int(right)]
            pm = Int64MultiArray()
            pm.data = list(self.last_pwm_lr)
            self.pwm_pub.publish(pm)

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
        yaw_now = time.monotonic()
        ydt = yaw_now - getattr(self, 'yaw_t', yaw_now)
        self.yaw_t = yaw_now
        if self.first:
            self.prev_distance = distance
            self.prev_yaw = raw_yaw
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.first = False

        if not hasattr(self, 'yaw_out'):
            self.yaw_out = raw_yaw
            self.imu_yaw_corr = raw_yaw
            self.still_s = 0.0

        dyaw = math.remainder(raw_yaw - self.prev_yaw, 2 * math.pi)

        # ---------------- 15s STATIONARY IMU CALIBRATION ----------------
        if self.cal_active:
            if not self.motor_stopped:
                self.reset_control()
                self.send_motor(0, 0)
                self.motor_stopped = True
            t0_l, t0_r = self.cal_ticks0
            if t0_l is not None and (left_ticks != t0_l or right_ticks != t0_r):
                self.cal_active = False
                self.publish_cal_status(
                    active=False, remaining_s=0.0, progress=0, ok=False,
                    message='Calibration aborted: wheels moved! Keep robot still and retry.'
                )
            else:
                if t0_l is None:
                    self.cal_ticks0 = (left_ticks, right_ticks)
                self.cal_acc[0] += ax
                self.cal_acc[1] += ay
                self.cal_acc[2] += (az - 1.0)
                self.cal_acc[3] += gx
                self.cal_acc[4] += gy
                self.cal_acc[5] += gz
                if 0.0 < ydt < 0.3:
                    self.cal_acc[6] += dyaw
                    self.cal_dt_sum += ydt
                self.cal_n += 1
                elapsed_cal = yaw_now - self.cal_t0
                rem = max(0.0, self.cal_dur - elapsed_cal)
                pct = min(99, int(100.0 * elapsed_cal / max(0.1, self.cal_dur)))
                if elapsed_cal >= self.cal_dur and self.cal_n >= 20:
                    n = float(self.cal_n)
                    self.ax_off = self.cal_acc[0] / n
                    self.ay_off = self.cal_acc[1] / n
                    self.az_off = self.cal_acc[2] / n
                    self.gx_off = self.cal_acc[3] / n
                    self.gy_off = self.cal_acc[4] / n
                    self.gz_off = self.cal_acc[5] / n
                    self.yaw_bias = (self.cal_acc[6] / self.cal_dt_sum) if self.cal_dt_sum > 1.0 else self.gz_off
                    self.still_s = 0.0
                    self.cal_active = False
                    offsets = dict(
                        calibrated_at=time.strftime('%Y-%m-%d %H:%M:%S'),
                        duration_s=round(elapsed_cal, 2),
                        samples=self.cal_n,
                        ax_off_g=round(self.ax_off, 5),
                        ay_off_g=round(self.ay_off, 5),
                        az_off_g=round(self.az_off, 5),
                        gx_off_rad_s=round(self.gx_off, 6),
                        gy_off_rad_s=round(self.gy_off, 6),
                        gz_off_rad_s=round(self.gz_off, 6),
                        gz_off_dps=round(math.degrees(self.gz_off), 4),
                        yaw_bias_rad_s=round(self.yaw_bias, 6),
                        yaw_bias_deg_min=round(math.degrees(self.yaw_bias) * 60.0, 2),
                    )
                    self.save_imu_offsets(offsets)
                    msg_txt = (f"IMU calibrated ({self.cal_n} samples, {elapsed_cal:.1f}s): "
                               f"gz offset {offsets['gz_off_dps']:+.3f} deg/s, "
                               f"yaw drift {offsets['yaw_bias_deg_min']:+.2f} deg/min.")
                    self.get_logger().info(msg_txt)
                    self.publish_cal_status(active=False, remaining_s=0.0, progress=100, ok=True,
                                            message=msg_txt, offsets=offsets)
                elif yaw_now - self.cal_last_pub >= 0.45:
                    self.cal_last_pub = yaw_now
                    self.publish_cal_status(
                        active=True, remaining_s=round(rem, 1), progress=pct, ok=True,
                        message=f'Calibrating IMU… {rem:.0f}s left (keep robot still, {self.cal_n} samples)'
                    )

        ax_c = ax - self.ax_off
        ay_c = ay - self.ay_off
        az_c = az - self.az_off
        gx_c = gx - self.gx_off
        gy_c = gy - self.gy_off
        gz_c = gz - self.gz_off

        ODOM_SCALE = 1.0997  # 2026-11-02: 1.00 m taped hand push = 1665.5 ticks; 70 mm wheel
        METERS_PER_TICK = math.pi * 0.065 / 374.0
        LEFT_TICK_SIGN = -1
        RIGHT_TICK_SIGN = 1

        d_left = (left_ticks - self.prev_left_ticks) * LEFT_TICK_SIGN
        d_right = (right_ticks - self.prev_right_ticks) * RIGHT_TICK_SIGN
        delta = 0.5 * (d_left + d_right) * METERS_PER_TICK * ODOM_SCALE

        self.control_step(d_left, d_right)

        moving = d_left != 0 or d_right != 0 or self.target_left != 0.0 or self.target_right != 0.0
        if moving:
            self.still_s = 0.0
            if 0.0 < ydt < 0.3:
                corr = dyaw - self.yaw_bias * ydt
                self.yaw_out += corr
                self.imu_yaw_corr += corr
        else:
            self.still_s += ydt if 0.0 < ydt < 0.3 else 0.0
            if not self.cal_active and self.still_s > 1.0 and 0.0 < ydt < 0.3:
                self.yaw_bias += 0.02 * (dyaw / ydt - self.yaw_bias)
        self.yaw_out = math.remainder(self.yaw_out, 2 * math.pi)
        self.imu_yaw_corr = math.remainder(self.imu_yaw_corr, 2 * math.pi)
        yaw = self.yaw_out

        # ============================================================
        # IMU (offset-compensated)
        # ============================================================

        imu = Imu()

        imu.header.stamp = now
        imu.header.frame_id = "imu_link"

        imu.linear_acceleration.x = ax_c * 9.80665
        imu.linear_acceleration.y = ay_c * 9.80665
        imu.linear_acceleration.z = az_c * 9.80665

        imu.angular_velocity.x = gx_c
        imu.angular_velocity.y = gy_c
        imu.angular_velocity.z = gz_c if (moving or abs(gz_c) > 0.004) else 0.0

        imu.orientation = self.yaw_to_quaternion(self.imu_yaw_corr)

        self.imu_pub.publish(imu)

        # ============================================================
        # ENCODER
        # ============================================================

        enc = Int64MultiArray()
        enc.data = [left_ticks, right_ticks]
        self.encoder_pub.publish(enc)
        pm = Int64MultiArray()
        pm.data = list(self.last_pwm_lr)
        self.pwm_pub.publish(pm)

        # ============================================================
        # ODOMETRY
        # ============================================================

        self.x += delta * math.cos(yaw)
        self.y += delta * math.sin(yaw)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = self.yaw_to_quaternion(yaw)

        odom_now = time.monotonic()
        odom_dt = odom_now - self.last_odom_time
        self.last_odom_time = odom_now
        if 0.0 < odom_dt < 0.3:
            self.odom_v += 0.5 * (delta / odom_dt - self.odom_v)
        odom.twist.twist.linear.x = self.odom_v
        odom.twist.twist.angular.z = gz_c if moving else 0.0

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
