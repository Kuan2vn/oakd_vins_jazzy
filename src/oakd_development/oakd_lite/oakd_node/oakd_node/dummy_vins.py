#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros
import time

class DummyVins(Node):
    def __init__(self):
        super().__init__('vins_estimator')
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/vins_estimator/odometry', 10)
        self.path_pub = self.create_publisher(Path, '/vins_estimator/path', 10)
        
        # TF
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        self.timer = self.create_timer(0.1, self.timer_callback) # 10 Hz
        self.start_time = self.get_clock().now()
        
        self.path = Path()
        self.path.header.frame_id = "world"

    def timer_callback(self):
        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds / 1e9
        
        # Simulate circular motion
        import math
        radius = 1.0
        w = 0.5
        x = radius * math.cos(w * elapsed)
        y = radius * math.sin(w * elapsed)
        z = 0.0
        
        # Odometry
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "world"
        odom.child_frame_id = "body"
        
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation.w = 1.0
        
        self.odom_pub.publish(odom)
        
        # Path
        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose
        self.path.header.stamp = now.to_msg()
        self.path.poses.append(pose)
        
        # Limit path size
        if len(self.path.poses) > 100:
            self.path.poses.pop(0)
            
        self.path_pub.publish(self.path)
        
        # TF
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = "body"
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.w = 1.0
        
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = DummyVins()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
