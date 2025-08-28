#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import time

class TFSimulator(Node):
    def __init__(self):
        super().__init__('tf_simulator')
        self.broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_tfs()

    def publish_static_tfs(self):
        robots = {
            'rgv1': (3144.96700000000001, 206.023),
            'rgv2': (167.86500000000001, 206.30000000000001),
            'rgv3': (187.16200000000001, 206.30000000000001),
            'rgv4': (207.816, 205.84800000000001),
            
        }

        for robot_name, (x, y) in robots.items():
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = 'map'
            tf.child_frame_id = f'{robot_name}/base_link'
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = 0.0
            tf.transform.rotation.y = 0.0
            tf.transform.rotation.z = 0.0
            tf.transform.rotation.w = 1.0
            self.broadcaster.sendTransform(tf)
            self.get_logger().info(f'Published static TF for {robot_name}')


def main(args=None):
    rclpy.init(args=args)
    node = TFSimulator()
    rclpy.spin(node)
    rclpy.shutdown()
