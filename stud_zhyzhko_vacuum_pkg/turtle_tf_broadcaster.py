#!/usr/bin/env python3
import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from turtlesim.msg import Pose


class TurtleTfBroadcasterNode(Node):

    def __init__(self):
        super().__init__('turtle_tf_broadcaster')
        self.tf_broadcaster_ = TransformBroadcaster(self)
        self.pose_subscriber_ = self.create_subscription(
            Pose, 'turtle1/pose', self.callback_pose, 10)
        self.get_logger().info('Turtle TF broadcaster has been started.')

    def callback_pose(self, pose: Pose):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = pose.x
        t.transform.translation.y = pose.y
        t.transform.rotation.z = math.sin(pose.theta / 2.0)
        t.transform.rotation.w = math.cos(pose.theta / 2.0)
        self.tf_broadcaster_.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleTfBroadcasterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
