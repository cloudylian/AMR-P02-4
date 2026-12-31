#!/usr/bin/env python3
"""Ubah /odom dari ESP32 menjadi TF odom -> base_link (untuk RViz, SLAM, Nav2)."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.br = TransformBroadcaster(self)
        # frame anak TF; default base_footprint (dipakai Nav2), apa pun child_frame_id dari ESP32
        self.child = self.declare_parameter('child_frame', 'base_footprint').value
        self.create_subscription(Odometry, 'odom', self.cb, 10)
        self.get_logger().info('Menunggu /odom dari ESP32 ...')

    def cb(self, m: Odometry):
        t = TransformStamped()
        t.header = m.header
        t.child_frame_id = self.child
        t.transform.translation.x = m.pose.pose.position.x
        t.transform.translation.y = m.pose.pose.position.y
        t.transform.rotation = m.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    try:
        rclpy.spin(OdomTf())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
