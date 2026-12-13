#!/usr/bin/env python3
## @file stage4d_graph_bootstrap.py
# @brief Load the packaged FAR visibility graph once graph_decoder is ready.
"""Load the packaged FAR visibility graph once graph_decoder is ready."""
import argparse, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
## @brief Load one packaged FAR visibility graph after the decoder service becomes available.
class Bootstrap(Node):
 ## @brief Configure one delayed packaged-graph publication after decoder startup.
 # @details Uses existing ROS endpoints `/read_file_dir`.
 # @param path Input/output file or resource path explicitly selected by the caller.
 # @param delay Explicit startup delay in seconds before the one-shot graph publication.
 def __init__(self,path,delay):
  super().__init__('stage4d_graph_bootstrap'); self.path=path; self.delay=delay; self.pub=self.create_publisher(String,'/read_file_dir',10); self.start=time.monotonic(); self.sent=False; self.create_timer(.2,self.tick)
 ## @brief Publish the retained visibility graph once after the configured startup delay.
 def tick(self):
  if self.sent or time.monotonic()-self.start<self.delay or self.count_subscribers('/read_file_dir')==0: return
  self.pub.publish(String(data=self.path)); self.sent=True; self.get_logger().info('Loaded FAR graph: '+self.path)
## @brief Wait for the graph decoder and request one load of the explicitly selected packaged visibility
#   graph.
def main():
 p=argparse.ArgumentParser(); p.add_argument('--graph-path',required=True); p.add_argument('--delay',type=float,default=3.0); a,_=p.parse_known_args(); rclpy.init(); n=Bootstrap(a.graph_path,a.delay)
 try: rclpy.spin(n)
 except KeyboardInterrupt: pass
 finally: n.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
