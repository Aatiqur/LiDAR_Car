import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

from tf2_ros import TransformBroadcaster


class OdomTFBroadcaster(Node):

    def __init__(self):

        super().__init__('odom_tf_broadcaster')

        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            20
        )

        self.get_logger().info(
            'Odom TF broadcaster started'
        )


    def odom_callback(self, msg):

        tf = TransformStamped()

        tf.header.stamp = msg.header.stamp

        tf.header.frame_id = "odom"

        tf.child_frame_id = "base_link"


        tf.transform.translation.x = (
            msg.pose.pose.position.x
        )

        tf.transform.translation.y = (
            msg.pose.pose.position.y
        )

        tf.transform.translation.z = 0.0


        tf.transform.rotation = (
            msg.pose.pose.orientation
        )


        self.tf_broadcaster.sendTransform(tf)



def main(args=None):

    rclpy.init(args=args)

    node = OdomTFBroadcaster()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()



if __name__ == '__main__':
    main()
