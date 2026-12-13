#!/usr/bin/env python3
## @file pointcloud_fields_check.py
# @brief Inspect received ROS point-cloud fields and publish no command or control output.
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


## @brief Inspect incoming point-cloud field layouts without publishing actuator commands.
class Check(Node):
    ## @brief Subscribe the explicit field-inspection utility to the selected point-cloud topic.
    # @details Uses existing ROS endpoints `/unilidar/cloud`.
    def __init__(self):
        super().__init__("pointcloud_fields_check")
        self.sub = self.create_subscription(PointCloud2, "/unilidar/cloud", self.cb, 10)

    ## @brief Print one observed point-cloud schema and retain the original field names/types.
    # @param msg Received ROS message; its original header/producer metadata remain authoritative. Reads
    #   `header`, `width`, `height`, `point_step`, `fields`.
    def cb(self, msg):
        print(f"frame_id={msg.header.frame_id} width={msg.width} height={msg.height} point_step={msg.point_step}")
        print("fields=" + ",".join(f"{f.name}:{f.datatype}@{f.offset}" for f in msg.fields))
        rclpy.shutdown()


## @brief Spin the read-only point-cloud layout inspector until shutdown and release its ROS node.
def main():
    rclpy.init()
    node = Check()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
