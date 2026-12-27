#!/usr/bin/env python3
from functools import partial

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from turtlesim.srv import Spawn


class ChargingStationsNode(Node):

    def __init__(self):
        super().__init__('charging_stations')

        self.declare_parameter('charger_names', ['charger_1', 'charger_2'])
        self.declare_parameter('charger_x', [1.0, 10.0])
        self.declare_parameter('charger_y', [1.0, 9.0])
        names = self.get_parameter('charger_names').value
        xs = self.get_parameter('charger_x').value
        ys = self.get_parameter('charger_y').value
        if not len(names) == len(xs) == len(ys):
            raise ValueError('charger_names, charger_x and charger_y '
                             'must have the same length')

        self.static_broadcaster_ = StaticTransformBroadcaster(self)
        transforms = []
        for name, x, y in zip(names, xs, ys):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'world'
            t.child_frame_id = name
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.w = 1.0
            transforms.append(t)
        self.static_broadcaster_.sendTransform(transforms)

        self.spawn_client_ = self.create_client(Spawn, 'spawn')
        while not self.spawn_client_.wait_for_service(1.0):
            self.get_logger().warn('Waiting for turtlesim /spawn service...')
        for name, x, y in zip(names, xs, ys):
            request = Spawn.Request()
            request.x = x
            request.y = y
            request.name = name
            future = self.spawn_client_.call_async(request)
            future.add_done_callback(partial(self.callback_spawn, name=name))

        self.get_logger().info(f'{len(names)} charging stations published.')

    def callback_spawn(self, future, name):
        if future.result().name:
            self.get_logger().info(f'Station {name} is visible in turtlesim.')
        else:
            self.get_logger().warn(
                f'Could not spawn {name} (maybe it already exists).')


def main(args=None):
    rclpy.init(args=args)
    node = ChargingStationsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
