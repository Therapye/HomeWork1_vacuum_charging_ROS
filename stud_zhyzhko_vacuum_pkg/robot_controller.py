#!/usr/bin/env python3
import math

from example_interfaces.msg import Float64
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from turtlesim.msg import Pose

ARRIVED = 0.3


class RobotControllerNode(Node):

    def __init__(self):
        super().__init__('robot_controller')

        self.declare_parameter('charger_names', ['charger_1', 'charger_2'])
        self.declare_parameter('low_battery', 20.0)
        self.declare_parameter('reserve', 5.0)
        self.declare_parameter('drain_per_meter', 2.0)
        self.declare_parameter('drain_idle', 0.1)
        self.declare_parameter('charge_rate', 10.0)
        self.charger_names_ = self.get_parameter('charger_names').value
        self.low_battery_ = self.get_parameter('low_battery').value
        self.reserve_ = self.get_parameter('reserve').value
        self.drain_per_meter_ = self.get_parameter('drain_per_meter').value
        self.drain_idle_ = self.get_parameter('drain_idle').value
        self.charge_rate_ = self.get_parameter('charge_rate').value

        self.mode_ = 'CLEANING'
        self.battery_ = 100.0
        self.speed_ = 0.0
        self.target_ = None
        self.dt_ = 0.05

        self.waypoints_ = self.make_route()
        self.waypoint_index_ = 0

        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)

        self.cmd_publisher_ = self.create_publisher(
            Twist, 'turtle1/cmd_vel', 10)
        self.battery_publisher_ = self.create_publisher(
            Float64, 'battery_level', 10)
        self.pose_subscriber_ = self.create_subscription(
            Pose, 'turtle1/pose', self.callback_pose, 10)
        self.battery_subscriber_ = self.create_subscription(
            Float64, 'set_battery', self.callback_set_battery, 10)
        self.timer_ = self.create_timer(self.dt_, self.control_loop)

        self.get_logger().info('[CLEANING] Robot started. Battery 100%.')

    def make_route(self):
        route = []
        left, right, y = 1.0, 10.0, 1.0
        while y <= 10.0:
            route += [(left, y), (right, y)]
            left, right = right, left
            y += 1.5
        return route

    def callback_pose(self, pose: Pose):
        self.speed_ = abs(pose.linear_velocity)

    def callback_set_battery(self, msg: Float64):
        self.battery_ = max(0.0, min(100.0, msg.data))
        self.get_logger().info(f'Battery set to {self.battery_:.0f}%')

    def control_loop(self):
        self.update_battery()
        try:
            if self.battery_ <= 0.0:
                self.stop_empty()
            elif self.mode_ == 'EMPTY':
                self.set_mode('CLEANING', 'Battery is not empty anymore.')
            elif self.mode_ == 'CLEANING':
                self.clean()
            elif self.mode_ == 'RETURN':
                self.return_to_station()
            elif self.mode_ == 'CHARGING' and self.battery_ >= 100.0:
                self.set_mode('CLEANING', 'Battery full. Back to cleaning.')
        except TransformException as ex:
            self.get_logger().warn(
                f'Waiting for TF: {ex}', throttle_duration_sec=1.0)

        msg = Float64()
        msg.data = self.battery_
        self.battery_publisher_.publish(msg)

    def update_battery(self):
        if self.mode_ == 'CHARGING':
            self.battery_ += self.charge_rate_ * self.dt_
        else:
            used = self.drain_idle_ + self.drain_per_meter_ * self.speed_
            self.battery_ -= used * self.dt_
        self.battery_ = max(0.0, min(100.0, self.battery_))

    def clean(self):
        distances = self.get_station_distances()
        nearest = min(distances, key=distances.get)

        needed = distances[nearest] * self.drain_per_meter_ + self.reserve_
        if self.battery_ < max(self.low_battery_, needed):
            self.target_ = nearest
            text = ', '.join(f'{n}: {d:.2f} m' for n, d in distances.items())
            self.set_mode('RETURN', f'Battery low ({self.battery_:.0f}%). '
                                    f'{text}. Going to {nearest}.')
            return

        x, y = self.world_to_robot(*self.waypoints_[self.waypoint_index_])
        if self.drive_to(x, y):
            self.waypoint_index_ += 1
            self.waypoint_index_ %= len(self.waypoints_)

    def return_to_station(self):
        if self.drive_to(*self.get_station_in_robot_frame(self.target_)):
            self.cmd_publisher_.publish(Twist())
            self.set_mode('CHARGING', f'Reached {self.target_} with '
                                      f'{self.battery_:.0f}%. Charging...')

    def stop_empty(self):
        if self.mode_ != 'EMPTY':
            self.cmd_publisher_.publish(Twist())
            self.set_mode('EMPTY', 'Battery is empty! Robot stopped.')

    def get_station_in_robot_frame(self, name):
        t = self.tf_buffer_.lookup_transform('base_link', name, Time())
        return t.transform.translation.x, t.transform.translation.y

    def get_station_distances(self):
        return {name: math.hypot(*self.get_station_in_robot_frame(name))
                for name in self.charger_names_}

    def world_to_robot(self, px, py):
        t = self.tf_buffer_.lookup_transform(
            'base_link', 'world', Time()).transform
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        x = t.translation.x + px * math.cos(yaw) - py * math.sin(yaw)
        y = t.translation.y + px * math.sin(yaw) + py * math.cos(yaw)
        return x, y

    def drive_to(self, x, y):
        distance = math.hypot(x, y)
        if distance < ARRIVED:
            return True
        bearing = math.atan2(y, x)
        cmd = Twist()
        cmd.angular.z = 4.0 * bearing
        if abs(bearing) < 0.3:
            cmd.linear.x = min(1.5 * distance, 2.0)
        self.cmd_publisher_.publish(cmd)
        return False

    def set_mode(self, mode, text):
        self.mode_ = mode
        self.get_logger().info(f'[{mode}] {text}')


def main(args=None):
    rclpy.init(args=args)
    node = RobotControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
