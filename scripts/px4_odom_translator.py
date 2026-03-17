#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleOdometry
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import tf2_ros
import numpy as np

class PX4OdomTranslator(Node):
    def __init__(self):
        super().__init__('px4_odom_translator')

        # PX4 requires this specific QoS profile
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscribe to PX4 odometry
        self.sub = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            px4_qos
        )

        # Publish standard ROS2 odometry
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # TF broadcaster for odom -> base_link
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info('PX4 Odometry Translator started')

    def odom_callback(self, msg):
        now = self.get_clock().now().to_msg()

        # ── NED (PX4) to ENU (ROS2) conversion ──
        # position (cast to float64 for ROS2 geometry_msgs)
        x =  float(msg.position[1])
        y =  float(msg.position[0])
        z = -float(msg.position[2])

        # quaternion
        qx =  float(msg.q[2])
        qy =  float(msg.q[1])
        qz = -float(msg.q[3])
        qw =  float(msg.q[0])

        # ── Publish nav_msgs/Odometry ──
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.odom_pub.publish(odom)

        # ── Broadcast TF: odom -> base_link ──
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = PX4OdomTranslator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()