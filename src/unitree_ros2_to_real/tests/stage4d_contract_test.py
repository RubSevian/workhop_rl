## @file stage4d_contract_test.py
# @brief Offline regression helpers and assertions for stage4d contract.
import pathlib
import unittest
ROOT = pathlib.Path(__file__).parents[1]
WORKHOP = ROOT.parents[1]
AUTONOMY = WORKHOP.parent / 'autonomy_nav_go2'

## @brief Check stage4d contract contracts, including original sensor chain and far remaps, mujoco raw
#   sensor contract, original point lio config.
class Stage4DOriginalStackContract(unittest.TestCase):
    ## @brief Verify that original sensor chain and far remaps.
    def test_original_sensor_chain_and_far_remaps(self):
        launch = (ROOT/'launch/stage4d_full_navigation.launch.py').read_text()
        for token in ('transform_everything', 'utlidar_sim.yaml', '/registered_scan', '/state_estimation',
                      "('/terrain_cloud', '/terrain_map_ext')", "('/scan_cloud', '/terrain_map')",
                      "('/terrain_local_cloud', '/registered_scan')", 'local_planner.launch', "'goalCloseDis': '0.3'"):
            self.assertIn(token, launch)
        self.assertNotIn('pointlio_state_adapter.py', launch)
        self.assertNotIn('stage4d_graph_bootstrap.py', launch)
    ## @brief Verify that mujoco raw sensor contract.
    def test_mujoco_raw_sensor_contract(self):
        source = (WORKHOP/'src/unitree_mujoco/simulate/src/main.cc').read_text()
        for token in ('/utlidar/cloud', '/utlidar/imu', 'mj_multiRay', 'environment_mask[0] = 1',
                      'modifier.resize(scan_hits_.size())', 'static_cast<float>(distance)*dir[0]',
                      'time; uint16_t ring', 'scan_start_time_', 'sensor_start_delay',
                      'next_imu_time_ = data->time + 0.01',
                      'mujoco_clock->Publish(d)'):
            self.assertIn(token, source)
        self.assertNotIn('exit(0);', source)
        self.assertNotIn('pthread_exit(NULL)', source)
    ## @brief Verify that original point lio config.
    def test_original_point_lio_config(self):
        config = (AUTONOMY/'src/slam/point_lio_unilidar/config/utlidar_sim.yaml').read_text()
        for token in ('/utlidar/transformed_cloud', '/utlidar/transformed_raw_imu',
                      'lidar_type: 5', 'scan_line: 18', 'timestamp_unit: 0', 'path_en: false'):
            self.assertIn(token, config)
    ## @brief Verify that stage4d includes original local planner launch.
    def test_stage4d_includes_original_local_planner_launch(self):
        stage4d = (ROOT/'launch/stage4d_full_navigation.launch.py').read_text()
        original = (AUTONOMY/'src/base_autonomy/local_planner/launch/local_planner.launch').read_text()
        self.assertIn('AnyLaunchDescriptionSource', stage4d)
        self.assertIn("'local_planner.launch'", stage4d)
        self.assertNotIn("Node(package='local_planner', executable='localPlanner'", stage4d)
        self.assertNotIn("Node(package='local_planner', executable='pathFollower'", stage4d)
        for token in ("'autonomyMode': 'true'", "'is_real_robot': 'false'",
                      "'sendSportCommand': 'false'", "'goalCloseDis': '0.3'",
                      "'publishSensorToVehicleTf': 'false'",
                      "'publishSensorToCameraTf': 'true'"):
            self.assertIn(token, stage4d)
        self.assertIn('<param name="useTerrainAnalysis" value="true" />', original)
        self.assertIn('<arg name="publishSensorToVehicleTf" default="true"/>', original)
        self.assertIn('<arg name="publishSensorToCameraTf" default="true"/>', original)

    ## @brief Verify that far parameters match the launch node name.
    def test_far_parameters_match_the_launch_node_name(self):
        launch = (ROOT/'launch/stage4d_full_navigation.launch.py').read_text()
        config = (AUTONOMY/'src/route_planner/far_planner/config/sim_pointlio.yaml').read_text()
        self.assertIn("Node(package='far_planner', executable='far_planner', name='far_planner'", launch)
        self.assertTrue(config.startswith('far_planner:\n  ros__parameters:'))
        self.assertIn('stage4d_terrain_diagnostics.py', launch)

    ## @brief Verify that click to navigate contract.
    def test_click_to_navigate_contract(self):
        config = (WORKHOP/'src/unitree_mujoco/simulate/config_go2_rars01_stage4d.yaml').read_text()
        self.assertIn('enable_interactive_goal_click: 1', config)
        self.assertIn('goal_click_drag_threshold_px: 5.0', config)
        self.assertIn('- floor', config)

        header = (WORKHOP/'src/unitree_mujoco/simulate/src/mujoco/simulate.h').read_text()
        viewer = (WORKHOP/'src/unitree_mujoco/simulate/src/mujoco/simulate.cc').read_text()
        for token in ('SceneClickEvent', 'ConfigureSceneClick', 'SetSceneClickCallback',
                      'SetSceneOverlayCallback'):
            self.assertIn(token, header)
        for token in ('mjv_select(', 'scene_click_drag_threshold_px_',
                      'scene_click_dragged_', 'SceneClickEvent::Action::kCtrlPrimaryClick'):
            self.assertIn(token, viewer)
        self.assertNotIn('rclcpp', viewer)

        main = (WORKHOP/'src/unitree_mujoco/simulate/src/main.cc').read_text()
        for token in ('MujocoNavigationGoalBridge', '/goal_point', '/navigation_cancel',
                      '/cmd_vel', 'goal_click_walkable_geoms', 'mjGEOM_SPHERE',
                      'world_frame_'):
            self.assertIn(token, main)

        far_header = (AUTONOMY/'src/route_planner/far_planner/include/far_planner/far_planner.h').read_text()
        far_source = (AUTONOMY/'src/route_planner/far_planner/src/far_planner.cpp').read_text()
        graph_header = (AUTONOMY/'src/route_planner/far_planner/include/far_planner/graph_planner.h').read_text()
        visualizer = (AUTONOMY/'src/route_planner/far_planner/src/planner_visualizer.cpp').read_text()
        self.assertIn('navigation_cancel_sub_', far_header)
        self.assertIn('NavigationCancelCallBack', far_source)
        self.assertIn('graph_planner_.CancelGoal()', far_source)
        self.assertIn('ClearNavigationVisuals()', far_source)
        self.assertIn('inline void CancelGoal()', graph_header)
        self.assertIn('ClearNavigationVisuals()', visualizer)
        cancel_body = far_source[far_source.index('void FARMaster::NavigationCancelCallBack'):far_source.index('void FARMaster::WaypointCallBack')]
        self.assertNotIn('ResetEnvironmentAndGraph()', cancel_body)
        self.assertNotIn('ResetCurrentGraph()', cancel_body)

        stop_script = (ROOT/'scripts/stage4d_stop_navigation.py').read_text()
        self.assertIn("'/navigation_cancel'", stop_script)
        self.assertIn("'/cmd_vel'", stop_script)
        self.assertNotIn("'/goal_point'", stop_script)

    ## @brief Verify that scene and rviz.
    def test_scene_and_rviz(self):
        scene = (WORKHOP/'src/unitree_mujoco/unitree_robots/go2_rars01/scene_stage4d.xml').read_text()
        self.assertIn('name="stage4d_obstacle_single_01"', scene)
        self.assertIn('group="0"', scene)
        rviz = (ROOT/'config/stage4d_full_navigation.rviz').read_text()
        for token in ('MuJoCo world grid', '/utlidar/cloud', '/utlidar/transformed_cloud', '/registered_scan',
                      '/terrain_map', '/terrain_map_ext', '/stage4d/scene_markers', 'Fixed Frame: map',
                      '/stage4d/ground_truth_path', '/stage4d/planner_footprint', '/free_paths'):
            self.assertIn(token, rviz)
        launch = (ROOT/'launch/stage4d_full_navigation.launch.py').read_text()
        self.assertIn('go2_rars01_stage4d_rviz.urdf', launch)
        self.assertIn('stage4d_planner_visualization.py', launch)
if __name__ == '__main__': unittest.main()
