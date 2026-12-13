#!/usr/bin/env python3
## @file stage4d_navigation_status.py
# @brief Print the retained Stage4D navigation diagnostic as readable terminal text.
"""Print the retained Stage4D navigation diagnostic as readable terminal text."""
import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


## @brief Display retained Stage4D diagnostic messages until a terminal navigation result is seen.
class Status(Node):
    ## @brief Subscribe the terminal status utility and initialize its one-shot completion state.
    # @details Uses existing ROS endpoints `/stage4d/navigation_explanation`.
    def __init__(self):
        super().__init__('stage4d_navigation_status')
        self.done = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/stage4d/navigation_explanation', self.callback, qos)
        self.create_timer(5.0, self.timeout)

    ## @brief Format available finite diagnostic values without manufacturing missing data.
    # @param value Measured/configured value checked or projected by this helper.
    # @return The selected success/available result or the explicit fallback from the conditional branch.
    @staticmethod
    def fmt(value):
        return 'n/a' if value is None else f'{float(value):.3f} m'

    ## @brief Decode and display one retained navigation diagnostic status.
    # @param message Received message or diagnostic text consumed by this adapter. Reads `data`.
    def callback(self, message):
        try:
            state = json.loads(message.data)
        except ValueError:
            print('Stage4D diagnostic is not valid JSON', file=sys.stderr)
            self.done = True
            return
        remaining = state.get('remaining_to_goal_m', {})
        far = state.get('far', {})
        local = state.get('local_planner', {})
        command = state.get('command', {})
        ready = state.get('readiness', {})
        goal = state.get('goal_map_xy_m')
        print('Stage4D navigation status')
        print(f'  state: {state.get("reason")}')
        print(f'  goal map XY: {goal}')
        print(f'  FAR: {far.get("reason")}; distance={self.fmt(far.get("distance_to_goal_m"))}; '
              f'path_size={far.get("path_size")}; failed={far.get("planning_failed")}')
        print(f'  localPlanner: {local.get("reason")}; relative_goal={self.fmt(local.get("relative_goal_distance_m"))}; '
              f'blocked={local.get("candidate_blocked")}/{local.get("candidate_total")}; '
              f'scored={local.get("candidate_scored")}')
        print(f'  remaining: planner={self.fmt(remaining.get("pointlio_planner"))}; '
              f'MuJoCo={self.fmt(remaining.get("mujoco_actual"))}; '
              f'disagreement={self.fmt(remaining.get("disagreement"))}')
        print('  localization audit: use /stage4d/localization_extrinsic_metrics for synchronized IMU-vs-IMU error')
        print(f'  unsynchronized Point-LIO IMU to GT base separation: '
              f'{self.fmt(state.get("unsynchronized_pointlio_imu_to_gt_base_xy_separation_m"))} (not a localization metric)')
        print(f'  FAR goals: original={far.get("goal_original_xyz")}; current={far.get("goal_current_xyz")}; '
              f'adjustment={self.fmt(far.get("goal_adjustment_distance_m"))}')
        print(f'  readiness: pre={ready.get("pre_goal_ready")}; post={ready.get("post_goal_ready")}; '
              f'blockers={ready.get("blockers")}')
        print(f'  command: cmd_vel={command.get("cmd_vel")}; safe={command.get("rl_safe_command")}')
        self.done = True

    ## @brief Report missing status after the bounded display wait.
    def timeout(self):
        print('No retained Stage4D diagnostic: start Stage4D first.', file=sys.stderr)
        self.done = True


## @brief Print retained simulation navigation diagnostics until completion or shutdown.
def main():
    rclpy.init()
    node = Status()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
