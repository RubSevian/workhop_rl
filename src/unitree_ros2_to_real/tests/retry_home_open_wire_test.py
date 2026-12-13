## @file retry_home_open_wire_test.py
# @brief Send the real Python HOME release plan through the C++ parser and validator.
"""Send the real Python HOME release plan through the C++ parser and validator."""
import subprocess
import sys
from types import SimpleNamespace

from first_grasp_mission_test import CFG
from mission.planning import Planning
from mission.plan_wire import encode_plan
from rars01_graspnet.config import load_config
from rars01_graspnet.gripper_geometry import RarsGripperGeometry


## @brief Parse the command-line options and run the explicitly invoked component entry point.
# @param native Native supplied to `subprocess.run` by this helper.
def main(native):
    planner = Planning.__new__(Planning)
    planner.cfg = CFG
    planner.grasp = load_config(CFG['paths']['grasp_config'])
    robot = planner.grasp['robot']
    gripper = robot['gripper']['rars01']
    geometry_fields = ('linkage_radius_m', 'connecting_rod_length_m', 'carriage_width_m',
                       'jaw_center_End_link_m', 'jaw_depth_m', 'jaw_height_m', 'R_grasp_End_link')
    planner.geometry = RarsGripperGeometry(
        **{key: gripper[key] for key in geometry_fields},
        maximum_width_m=robot['rars01']['max_grasp_width_m'],
        motor_angle_limit_rad=gripper['angle_open'],
    )
    # Isolate the wire/admission contract from the geometry worker and ROS.
    planner.collision_scene = lambda sample: sample['scene_snapshot']
    planner.collision = SimpleNamespace(check=lambda *args, **kwargs: True)
    feedback = [.006, -.004, 0., 0., 0., 0., -.01]
    owner = dict(arm_home_ready=True, gripper_command_active=True, grasp_assessment='NOT_GRASPED',
                 grasp_assessment_reason='EMPTY_AT_CLOSED_STOP', gripper_hold_target=.08)
    result = planner.retry_home_open(dict(q7=feedback, scene_snapshot={}), owner)['trajectory']
    bounds = planner._command_joint_bounds
    assert result['points'][0][6] == 0.
    assert all(q[:6] == result['points'][0][:6] for q in result['points'])
    assert result['points'][0][1] == 0.
    result.update(id=2, goal_revision=1, session_id='mission', owner_session_id='arm',
                  navigation_session_id='nav', lower=bounds[:, 0].tolist(),
                  upper=bounds[:, 1].tolist(), feedback=feedback,
                  gripper_velocity=robot['rars01']['position_velocity_limits_rad_s'][6],
                  confirmation_s=CFG['grasp_assessment']['confirmation_duration_s'],
                  closed_tolerance=CFG['collision']['gripper_closed_measurement_tolerance_rad'])
    subprocess.run([native, '--check-home-release'], input=encode_plan(result), text=True,
                   check=True, timeout=10)


if __name__ == '__main__':
    main(sys.argv[1])
