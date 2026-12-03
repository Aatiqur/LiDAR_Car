import serial
import time
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist


class MotorNode(Node):

    def __init__(self):

        super().__init__('motor_control_node')

        self.port = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'

        self.ser = serial.Serial(
            self.port,
            115200,
            timeout=0.1,
            write_timeout=0.2
        )

        self.get_logger().info(
            "Motor controller connected"
        )


        self.last_cmd_time = time.monotonic()


        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )


        self.timer = self.create_timer(
            0.1,
            self.watchdog
        )


    def send_motor(self,left,right):

        command = f"MOTOR,{left},{right}\n"

        self.ser.write(
            command.encode()
        )

        self.get_logger().info(
            command.strip()
        )


    def cmd_callback(self,msg):

        self.last_cmd_time = time.monotonic()


        linear = msg.linear.x
        angular = msg.angular.z


        # Wheel center spacing: 0.260 m outside span minus 0.028 m tire width.
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.send_motor(0, 0)
            self.get_logger().warning('Rejected nonfinite velocity command')
            return
        linear = max(-0.5, min(0.5, linear))
        angular = max(-1.0, min(1.0, angular))
        wheel_base = 0.232


        left = linear - angular*wheel_base/2
        right = linear + angular*wheel_base/2


        MAX_PWM = 120
        MAX_SPEED = 0.5
        # Original firmware PWM ceiling, including combined translation and turn.
        TEST_PWM_CAP = 120


        left_pwm = int(
            max(
                min(left/MAX_SPEED*MAX_PWM, TEST_PWM_CAP),
                -TEST_PWM_CAP
            )
        )


        right_pwm = int(
            max(
                min(right/MAX_SPEED*MAX_PWM, TEST_PWM_CAP),
                -TEST_PWM_CAP
            )
        )


        self.send_motor(
            left_pwm,
            right_pwm
        )


    def watchdog(self):

        elapsed = time.monotonic() - self.last_cmd_time

        if elapsed > 0.5:

            self.send_motor(
                0,
                0
            )



def main(args=None):

    rclpy.init(args=args)

    node = MotorNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.send_motor(0,0)

        node.ser.close()

        node.destroy_node()

        rclpy.shutdown()



if __name__ == '__main__':

    main()
