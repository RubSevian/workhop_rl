"""Checked open-jaw approach. The observed face is a conservative half-space."""
import time
import numpy as np
from .box_geometry import estimate_face


def observe_plane(planner, context):
    planner.resume_camera()
    detection = planner.detect(context, planner.cfg['search']['observations'],
                               required=planner.cfg['search'].get('confirmation_frames', 2))
    if detection is None:
        raise ValueError('BOX_NOT_CONFIRMED')
    _, depth, detected, at, _ = detection
    rows, cols = np.nonzero(detected.mask)
    height, width = depth.shape
    if (len(rows) < 1000 or not .3*width < np.median(cols) < .7*width
            or min(rows) <= 2 or min(cols) <= 2 or max(rows) >= height-3 or max(cols) >= width-3):
        raise ValueError('BOX_NOT_FULLY_VISIBLE_AHEAD')
    distortion = getattr(planner.camera, 'D', None)
    if distortion is None:
        raise ValueError('BOX_CAMERA_DISTORTION_MISSING')
    center, normal, corners, quality = estimate_face(depth, planner.camera.K, detected.mask, distortion)
    world_camera = at['odom_arm'] @ at['arm_camera']
    center_world = (world_camera @ np.r_[center, 1])[:3]
    normal_world = world_camera[:3, :3] @ normal
    return dict(point_map=center_world.tolist(), outward_map=normal_world.tolist(),
                captured_ns=at['capture_mono_ns'], quality=quality)


def refresh_home_plane(planner, context):
    """The box may have moved during manual walking; never reuse its old pose."""
    try:
        plane = observe_plane(planner, context)
    except (ValueError, RuntimeError) as error:
        raise ValueError('BOX_HOME_REOBSERVATION_REQUIRED:'+str(error)) from error
    finally:
        planner.pause_camera()
    planner.box_plane = plane


def approach(planner, request, context, sample, start):
    from utils.transforms import mat4_to_pose6d
    plane = observe_plane(planner, context)
    center_world = np.asarray(plane['point_map'])
    normal_world = np.asarray(plane['outward_map'])
    quality = plane['quality']
    fresh = context(None, None)
    arm_camera, odom_arm = planner.eye.chain(fresh['capture_ns'], fresh['feedback_ns'], fresh['q'],
                                            fresh['odom_mono_ns'], fresh['odom_vehicle'])
    reference_ns = time.monotonic_ns()
    arm_world = np.linalg.inv(odom_arm)
    center = (arm_world @ np.r_[center_world, 1])[:3]
    normal = arm_world[:3, :3] @ normal_world
    inward = -normal
    if inward[0] < .75:
        raise ValueError('BOX_FACE_OUTSIDE_FORWARD_SECTOR')
    side = np.cross([0, 0, 1], inward)
    side /= np.linalg.norm(side)
    rotation = np.column_stack((inward, side, np.cross(inward, side)))
    width_m = planner.grasp['robot']['rars01']['max_grasp_width_m']
    opened = planner.geometry.motor_angle_for_width(width_m)
    if abs(start[6]-opened) > planner.cfg['execution']['joint_reached_tolerance_rad']:
        raise ValueError('BOX_OPEN_GRIPPER_UNCONFIRMED')
    # Target the front of the fingers, not the End_link origin inside the tool.
    tip = planner.geometry.jaw_center + np.array([planner.geometry.jaw_depth_m/2, 0, 0])
    clearance = planner.cfg['christmas']['face_clearance_m']
    target = np.eye(4)
    target[:3, :3] = rotation
    reference = start[:6].copy()
    targets = []
    for offset in np.linspace(clearance+.05, clearance, 11):
        planner.collision.check_deadline()
        target[:3, 3] = center + normal*offset - rotation@tip
        solution = planner.ik.solve(*mat4_to_pose6d(target), reference_joints=reference)
        if not solution.success:
            raise ValueError('BOX_APPROACH_IK_FAILED')
        reference = solution.joints.copy()
        targets.append(reference)
    planner.box_plane = plane
    points = planner.samples(start, targets, planner.grasp['robot']['ready_pose']['duration'], opened)
    trajectory = planner.checked(points, fresh, False, reference_ns=reference_ns)
    planner.pause_camera()
    trajectory['box_face'] = dict(planner.box_plane, quality=quality, clearance_m=clearance)
    return dict(trajectory=trajectory)
