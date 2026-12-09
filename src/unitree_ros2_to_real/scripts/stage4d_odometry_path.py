#!/usr/bin/env python3
## @file stage4d_odometry_path.py
# @brief Diagnostics-only Point-LIO trajectory; /path stays owned by localPlanner.
"""Diagnostics-only Point-LIO trajectory; /path stays owned by localPlanner."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

## @brief Retain a bounded visualization trajectory from Point-LIO odometry with original timestamps.
class PathMirror(Node):
    ## @brief Subscribe to measured Point-LIO odometry and create a diagnostics-only path publisher.
    # @details Uses existing ROS endpoints `/point_lio/path`, `/state_estimation`.
    def __init__(self):
        super().__init__('stage4d_odometry_path')
        self.path = Path()
        self.pub = self.create_publisher(Path, '/point_lio/path', 10)
        self.create_subscription(Odometry, '/state_estimation', self.on_odom, 10)
    ## @brief Publish at most 2000 retained odometry poses using the original frame and ROS timestamps.
    # @param odom Original stamped measured odometry; the header time is not renewed by projection.
    def on_odom(self, odom):
        pose = PoseStamped(); pose.header = odom.header; pose.pose = odom.pose.pose
        self.path.header = odom.header; self.path.poses.append(pose)
        self.path.poses = self.path.poses[-2000:]
        self.pub.publish(self.path)
## @brief Spin the bounded Point-LIO trajectory mirror without taking ownership of the local planner path.
def main():
    rclpy.init(); node = PathMirror()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
