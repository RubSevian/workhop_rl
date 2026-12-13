## @file transforms.py
# @brief Validated SE(3), stamped feedback and eye-in-hand transforms. No SDK.
"""Validated SE(3), stamped feedback and eye-in-hand transforms. No SDK."""
import numpy as np
from scipy.spatial.transform import Rotation

# Exact tolerances of the original allclose checks (rtol=1e-5). These
# fixed-size checks run for every scene pose, including its history samples.
_LAST_ROW = np.array([0., 0., 0., 1.])
_LAST_ROW_TOLERANCE = 1e-8 + 1e-5 * _LAST_ROW
_ROTATION_IDENTITY = np.eye(3)
_ROTATION_TOLERANCE = 1e-6 + 1e-5 * _ROTATION_IDENTITY

## @brief Validate a finite SE(3) matrix and proper rotation before using it as geometry.
# @param value Measured/configured value checked or projected by this helper.
# @return Validated finite 4x4 SE(3) matrix; translation uses metres and rotation is orthonormal with
#   positive determinant.
# @throws ValueError when `INVALID_TRANSFORM`.
# @throws ValueError when `INVALID_ROTATION`.
def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4,4) or not np.isfinite(t).all()
            or not (np.abs(t[3] - _LAST_ROW) <= _LAST_ROW_TOLERANCE).all()):
        raise ValueError('INVALID_TRANSFORM')
    r = t[:3,:3]
    if (not (np.abs(r.T@r - _ROTATION_IDENTITY) <= _ROTATION_TOLERANCE).all()
            or abs(np.linalg.det(r)-1)>1e-6):
        raise ValueError('INVALID_ROTATION')
    return t

## @brief Convert finite XYZ/normalized-quaternion pose data into a homogeneous transform.
# @param pose Position/orientation representation in the coordinate frame required by the surrounding
#   geometry API.
# @return Rigid 4x4 transform formed from XYZ metres and quaternion (qx,qy,qz,qw).
# @throws ValueError when `INVALID_POSE`.
def pose_matrix(pose):
    p = np.asarray(pose, dtype=float)
    if p.shape != (7,) or not np.isfinite(p).all() or abs(np.linalg.norm(p[3:])-1)>1e-3:
        raise ValueError('INVALID_POSE')
    t = np.eye(4);t[:3,3] = p[:3];t[:3,:3] = Rotation.from_quat(p[3:]).as_matrix()
    return t

## @brief Measure translation in metres and relative rotation angle in radians.
# @param a First seven-value pose [x,y,z,qx,qy,qz,qw] with translation in metres.
# @param b Second pose in the same frame and representation as a.
# @return Pair (translation separation in metres, relative rotation magnitude in radians).
def pose_distance(a, b):
    a, b = pose_matrix(a), pose_matrix(b)
    return float(np.linalg.norm(a[:3,3]-b[:3,3])), float(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude())

## @brief Build a fixed homogeneous transform from XYZ metres and roll/pitch/yaw radians.
# @param value Measured/configured value checked or projected by this helper. Reads `xyz_m`, `rpy_rad`.
# @return Validated 4x4 fixed transform formed from XYZ metres and XYZ roll/pitch/yaw radians.
# @throws ValueError when `VEHICLE_MOUNT_MISSING`.
def xyzrpy(value):
    if not isinstance(value, dict):
        raise ValueError('VEHICLE_MOUNT_MISSING')
    t = np.eye(4)
    t[:3,3] = value['xyz_m'];t[:3,:3] = Rotation.from_euler('xyz', value['rpy_rad']).as_matrix()
    return rigid(t)

## @brief Read one required fixed URDF joint transform without constructing a robot SDK.
# @param urdf Robot-description path supplying the existing kinematic frame chain.
# @param name Source, topic, operation or field identifier selecting the retained state entry.
# @return Validated parent-to-child transform of the named fixed URDF joint.
# @throws ValueError when `FIXED_MOUNT_JOINT_MISSING`.
# @throws ValueError when `FIXED_MOUNT_ORIGIN_MISSING`.
def fixed_joint(urdf,name):
    import xml.etree.ElementTree as ET
    joint=next((j for j in ET.parse(urdf).getroot().findall('joint') if j.get('name')==name),None)
    if joint is None or joint.get('type')!='fixed':raise ValueError('FIXED_MOUNT_JOINT_MISSING')
    origin=joint.find('origin')
    if origin is None:raise ValueError('FIXED_MOUNT_ORIGIN_MISSING')
    return xyzrpy(dict(xyz_m=[float(x) for x in origin.get('xyz','0 0 0').split()],rpy_rad=[float(x) for x in origin.get('rpy','0 0 0').split()]))

## @brief Compose validated calibration, FK and measured body transforms for eye-in-hand geometry.
class EyeInHand:
    ## @brief Load validated eye-in-hand calibration and the existing fixed mount compensation chain.
    # @param path Input/output file or resource path explicitly selected by the caller.
    # @param fk Forward-kinematics adapter; this helper does not create motor control authority.
    # @param vehicle_mount Configured vehicle-to-arm-mount transform.
    # @param max_age_s Maximum permitted original observation age in seconds.
    # @param mount_arm Validated fixed arm-mount-to-arm-base transform.
    # @param frame_chain Optional configured frame-chain adapter.
    # @param compensation Existing fixed calibration compensation values.
    # @throws ValueError when `WRONG_HAND_EYE_MODE`.
    def __init__(self, path, fk, vehicle_mount, max_age_s, mount_arm, frame_chain=None, compensation=None):
        data = np.load(path, allow_pickle=False)
        if str(data['mode'][0]) != 'eye_in_hand':
            raise ValueError('WRONG_HAND_EYE_MODE')
        self.end_camera, self.fk = rigid(data['T_result']), fk
        self.vehicle_mount = xyzrpy(vehicle_mount)
        # Existing, unchanged URDF fixed joint arm_mount_to_base_link.
        self.mount_arm = rigid(mount_arm)
        self.compensation=np.eye(4)
        self.compensation[:3,3]=[float((compensation or {}).get(axis,0.)) for axis in 'xyz']
        rigid(self.compensation)
        self.frame_chain=frame_chain
        self.max_age_ns = int(max_age_s*1e9)
        self.odom_max_age_ns = self.max_age_ns

    ## @brief Resolve camera and arm transforms only when the original capture/feedback/odometry ages are
    #   valid.
    # @param rgbd_ns Original RGB-D exposure timestamp in nanoseconds.
    # @param feedback_ns Original arm feedback timestamp in host-monotonic nanoseconds.
    # @param joints Joint-coordinate angles in radians in the configured arm order.
    # @param odom_ns Original body/odometry measurement timestamp in nanoseconds.
    # @param odom_vehicle Measured vehicle transform in the odometry/map frame.
    # @return Pair (arm-to-camera transform, odometry-to-arm transform), each a validated 4x4 matrix.
    # @throws ValueError when `RGBD_TF_FEEDBACK_STALE`.
    def chain(self, rgbd_ns, feedback_ns, joints, odom_ns, odom_vehicle):
        if not (0 <= rgbd_ns-feedback_ns <= self.max_age_ns and 0 <= rgbd_ns-odom_ns <= self.odom_max_age_ns):
            raise ValueError('RGBD_TF_FEEDBACK_STALE')
        arm_camera = self.compensation @ rigid(self.fk.forward(joints)) @ self.end_camera
        odom_arm = (self.frame_chain.arm(odom_vehicle) if self.frame_chain is not None
                    else rigid(odom_vehicle) @ self.vehicle_mount @ self.mount_arm)
        return rigid(arm_camera), rigid(odom_arm)

    ## @brief Anchor a camera-frame grasp into the measured world arm transform.
    # @param arm_camera Camera transform in arm-base coordinates.
    # @param odom_arm Arm-base transform in the odometry/world frame.
    # @param camera_grasp Grasp transform in camera coordinates.
    # @return Grasp transform in the odometry/world frame, with translation in metres.
    @staticmethod
    def anchor(arm_camera, odom_arm, camera_grasp):
        return rigid(odom_arm) @ rigid(arm_camera) @ rigid(camera_grasp)

    ## @brief Express a world-anchored grasp in the current arm-base frame.
    # @param odom_arm_now Current measured arm-base transform in odometry coordinates.
    # @param odom_grasp Grasp transform anchored in odometry/world coordinates.
    # @return Grasp transform in the current measured arm-base frame, with translation in metres.
    @staticmethod
    def rebase(odom_arm_now, odom_grasp):
        return np.linalg.inv(rigid(odom_arm_now)) @ rigid(odom_grasp)
