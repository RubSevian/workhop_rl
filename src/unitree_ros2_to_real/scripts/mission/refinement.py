## @file refinement.py
# @brief Bounded FK camera framing; no actuator IO. New tilt paths require collision admission.
"""Bounded FK camera framing; no actuator IO. New tilt paths require collision admission."""
import numpy as np


## @brief Choose a bounded joint-1 correction that centers the observed target within yaw limits.
# @param current Current measured joint configuration or retained observation.
# @param camera_point Measured target coordinates in the current camera frame.
# @param lower Lower joint-coordinate bounds in radians.
# @param upper Upper joint-coordinate bounds in radians.
# @param max_yaw Maximum allowed candidate yaw correction in radians.
# @param tolerance Numerical/measurement allowance in the units of the compared quantity.
# @return Tuple of `yaw`, `dict(mode='scan_joint1_yaw', before_rad=before, after_rad=after, delta_rad=yaw -
#   current, centered=after <= tolerance)`.
# @throws ValueError when `INVALID_REFINE_LIMITS`.
# @throws ValueError when `REFINE_TARGET_BEHIND_CAMERA`.
# @throws ValueError when `REFINE_START_OUTSIDE_LIMITS`.
def select_scan_yaw(current, camera_point, lower, upper, max_yaw, tolerance):
    if not np.isfinite([current,lower,upper,max_yaw,tolerance]).all() or max_yaw<=0 or tolerance<0 or lower>upper:
        raise ValueError('INVALID_REFINE_LIMITS')
    ## @brief Measure the residual target-centering yaw error for one candidate correction.
    # @param q Measured or candidate joint-angle vector in radians.
    # @return Computed numeric value in the units of the corresponding input fields.
    def error(q):
        p=np.asarray(camera_point(float(q)),dtype=float)
        if p.shape!=(3,) or not np.isfinite(p).all() or p[2]<=0:
            return float('inf')
        return abs(float(np.arctan2(p[0],p[2])))
    before=error(current)
    if not np.isfinite(before):raise ValueError('REFINE_TARGET_BEHIND_CAMERA')
    lo=max(lower,current-max_yaw);hi=min(upper,current+max_yaw)
    if lo>hi:raise ValueError('REFINE_START_OUTSIDE_LIMITS')
    yaw=current;after=before
    if before>tolerance:
        # Include the current pose; never choose a worse view or cross limits.
        for q in np.linspace(lo,hi,101):
            e=error(q)
            if e<after: yaw=float(q);after=e
    return yaw,dict(mode='scan_joint1_yaw',before_rad=before,after_rad=after,
                    delta_rad=yaw-current,centered=after<=tolerance)


## @brief Union of visible mask and detector box; cannot infer hidden object extent.
# @param mask Target segmentation membership mask in image coordinates.
# @param bbox Detector bounding box in image coordinates.
# @param image_shape Image dimensions used for projection and frame-bound checks.
# @param margin_fraction Fractional image-edge margin required by the view calculation.
# @return New dictionary with `bounds_px`, `margin_fraction`, `full_view`, `clipped` fields.
# @throws ValueError when `INVALID_VIEW_MARGIN`.
# @throws ValueError when `INVALID_TARGET_VIEW`.
def frame_bounds(mask, bbox, image_shape, margin_fraction):
    """Union of visible mask and detector box; cannot infer hidden object extent."""
    height, width = image_shape[:2]
    if not 0 < margin_fraction < .25:
        raise ValueError('INVALID_VIEW_MARGIN')
    b = np.asarray(bbox, dtype=float)
    m = np.asarray(mask)
    if (b.shape != (4,) or not np.isfinite(b).all() or m.shape != (height, width)
            or not np.any(m) or b[2] <= b[0] or b[3] <= b[1]):
        raise ValueError('INVALID_TARGET_VIEW')
    yy, xx = np.nonzero(m)
    b = np.array([min(b[0],xx.min()), min(b[1],yy.min()),
                  max(b[2],xx.max()), max(b[3],yy.max())])
    limits = np.array([margin_fraction*width, margin_fraction*height,
                       (1-margin_fraction)*width-1, (1-margin_fraction)*height-1])
    good = bool(np.all(b[:2] >= limits[:2]) and np.all(b[2:] <= limits[2:]))
    return dict(bounds_px=b.tolist(), margin_fraction=margin_fraction, full_view=good,
                clipped=bool(b[0]<=0 or b[1]<=0 or b[2]>=width-1 or b[3]>=height-1))


## @brief Bounded joint1/joint4 FK search. Result requires path checking and fresh RGB-D.
# @param current Current measured joint configuration or retained observation.
# @param camera_pose Callable mapping an arm joint vector in radians to a 4x4 world/odometry camera pose.
# @param world_corners Target bounding corners expressed in the world frame.
# @param K Camera intrinsic matrix for projecting the measured RGB-D observation.
# @param image_shape Image dimensions used for projection and frame-bound checks.
# @param lower Lower joint-coordinate bounds in radians.
# @param upper Upper joint-coordinate bounds in radians.
# @param yaw_bounds Lower and upper allowed yaw coordinates in radians.
# @param scan_pitch Existing scanning-pose pitch/joint coordinate in radians.
# @param max_yaw Maximum allowed candidate yaw correction in radians.
# @param max_pitch Maximum permitted view pitch correction in radians.
# @param max_translation Maximum permitted candidate camera translation in metres.
# @param margin_fraction Fractional image-edge margin required by the view calculation.
# @param check_cancel Cancellation checkpoint invoked during bounded computation.
# @return Pair (bounded six-joint candidate in radians, predicted framing diagnostics). The result requires
#   collision/path checks and fresh RGB-D verification.
# @throws ValueError when `INVALID_FULL_VIEW_LIMITS`.
# @throws ValueError when `REFINE_TARGET_BEHIND_CAMERA`.
# @throws ValueError when `REFINE_START_OUTSIDE_LIMITS`.
def select_full_view(current, camera_pose, world_corners, K, image_shape,
                     lower, upper, yaw_bounds, scan_pitch, max_yaw, max_pitch,
                     max_translation, margin_fraction, check_cancel=lambda: None):
    """Bounded joint1/joint4 FK search. Result requires path checking and fresh RGB-D.

    Corners at observed target depth predict framing, not visibility of unseen parts.
    Production uses joint4 URDF bounds; optional tighter bounds support archived audits.
    """
    q = np.asarray(current, dtype=float)
    lo, hi = np.asarray(lower,float), np.asarray(upper,float)
    K = np.asarray(K,float); corners=np.asarray(world_corners,float)
    if (q.shape!=(6,) or lo.shape!=(6,) or hi.shape!=(6,) or K.shape!=(3,3)
            or corners.shape!=(4,3) or not all(np.isfinite(a).all() for a in (q,lo,hi,K,corners))
            or np.any(lo>hi) or max_yaw<=0
            or (max_pitch is not None and (not np.isfinite(max_pitch) or max_pitch<=0))
            or (max_translation is not None and (not np.isfinite(max_translation) or max_translation<=0))
            or not 0<margin_fraction<.25):
        raise ValueError('INVALID_FULL_VIEW_LIMITS')
    height,width=image_shape[:2];origin=np.asarray(camera_pose(q))[:3,3]
    ## @brief Project the target corners for one bounded camera-view candidate.
    # @param candidate One proposed grasp or motion candidate; it is not an execution approval.
    # @return Pair (lexicographic framing cost, predicted pixel/translation diagnostics), or None for
    #   behind-camera/nonfinite corners or excessive camera translation.
    def evaluate(candidate):
        pose=np.asarray(camera_pose(candidate));local=(corners-pose[:3,3])@pose[:3,:3]
        if (np.any(local[:,2]<=0) or not np.isfinite(local).all()
                or (max_translation is not None and np.linalg.norm(pose[:3,3]-origin)>max_translation+1e-9)):return None
        pixels=local@K.T;pixels=pixels[:,:2]/pixels[:,2,None]
        uv=pixels/np.array([width-1,height-1]);low=uv.min(0);high=uv.max(0)
        size=np.array([width,height],float)
        overflow=(np.maximum(margin_fraction*size-pixels.min(0),0)
                  +np.maximum(pixels.max(0)-((1-margin_fraction)*size-1),0))/size
        center=(low+high)/2
        # Full containment precedes centering; tiny clipping must not win on center error.
        cost=(bool(np.any(overflow>1e-9)),float(np.sum(overflow**2)),float(np.sum((center-.5)**2)))
        return cost,dict(predicted_bounds_px=np.r_[pixels.min(0),pixels.max(0)].tolist(),
            predicted_full_view=bool(np.all(overflow<=1e-9)),center_error_fraction=float(np.linalg.norm(center-.5)),
            camera_translation_m=float(np.linalg.norm(pose[:3,3]-origin)))
    before=evaluate(q)
    if before is None:raise ValueError('REFINE_TARGET_BEHIND_CAMERA')
    best=q.copy();score,detail=before
    ylo=max(lo[0],yaw_bounds[0],q[0]-max_yaw);yhi=min(hi[0],yaw_bounds[1],q[0]+max_yaw)
    plo=lo[3] if max_pitch is None else max(lo[3],scan_pitch-max_pitch)
    phi=hi[3] if max_pitch is None else min(hi[3],scan_pitch+max_pitch)
    if ylo>yhi or plo>phi:raise ValueError('REFINE_START_OUTSIDE_LIMITS')
    for yaw in np.unique(np.r_[np.linspace(ylo,yhi,21),q[0]]):
        check_cancel()
        for pitch in np.unique(np.r_[np.linspace(plo,phi,21),q[3]]):
            candidate=q.copy();candidate[0]=yaw;candidate[3]=pitch
            if np.any(candidate<lo) or np.any(candidate>hi):continue
            value=evaluate(candidate)
            if value is not None and value[0]<score:
                best=candidate;score,detail=value
    # Refine resolution after searching the complete URDF pitch interval.
    coarse=best.copy();dy=(yhi-ylo)/20;dp=(phi-plo)/20
    for yaw in np.linspace(max(ylo,coarse[0]-dy),min(yhi,coarse[0]+dy),21):
        check_cancel()
        for pitch in np.linspace(max(plo,coarse[3]-dp),min(phi,coarse[3]+dp),21):
            candidate=q.copy();candidate[0]=yaw;candidate[3]=pitch
            value=evaluate(candidate)
            if value is not None and value[0]<score:
                best=candidate;score,detail=value
    return best,dict(mode='bounded_full_view',before=before[1],after=detail,
                     delta_rad=(best-q).tolist(),requires_fresh_verification=True)


## @brief Up to three farther camera targets, derived from view size and RGB-D range.
# @param current Current measured joint configuration or retained observation.
# @param camera_pose Callable mapping an arm joint vector in radians to a 4x4 world/odometry camera pose.
# @param solve_camera_pose Existing kinematic solver for the proposed bounded camera pose.
# @param world_corners Target bounding corners expressed in the world frame.
# @param K Camera intrinsic matrix for projecting the measured RGB-D observation.
# @param image_shape Image dimensions used for projection and frame-bound checks.
# @param lower Lower joint-coordinate bounds in radians.
# @param upper Upper joint-coordinate bounds in radians.
# @param yaw_bounds Lower and upper allowed yaw coordinates in radians.
# @param max_yaw Maximum allowed candidate yaw correction in radians.
# @param margin_fraction Fractional image-edge margin required by the view calculation.
# @param max_depth Maximum admitted depth in the configured camera range units.
# @param check_cancel Cancellation checkpoint invoked during bounded computation.
# @return Ordered list of zero entries. The computed or retained `result` value.
# @throws ValueError when `INVALID_TARGET_VIEW`.
# @throws ValueError when `REFINE_TARGET_BEHIND_CAMERA`.
def distant_view_candidates(current, camera_pose, solve_camera_pose, world_corners, K,
                            image_shape, lower, upper, yaw_bounds, max_yaw,
                            margin_fraction, max_depth, check_cancel=lambda: None):
    """Up to three farther camera targets, derived from view size and RGB-D range.

    IK solutions and image projections are predictions; every returned route must
    pass the normal collision checker and fresh-image verification before grasping.
    """
    q=np.asarray(current,float);lo=np.asarray(lower,float);hi=np.asarray(upper,float)
    corners=np.asarray(world_corners,float);pose=np.asarray(camera_pose(q),float)
    center=corners.mean(0);ray=center-pose[:3,3];distance=float(np.linalg.norm(ray))
    if distance<=0 or not np.isfinite(distance):raise ValueError('INVALID_TARGET_VIEW')
    local=(corners-pose[:3,3])@pose[:3,:3]
    if np.any(local[:,2]<=0):raise ValueError('REFINE_TARGET_BEHIND_CAMERA')
    pixels=local@np.asarray(K).T;pixels=pixels[:,:2]/pixels[:,2,None]
    h,w=image_shape[:2]
    fraction=np.ptp(pixels,axis=0)/np.array([w-1,h-1])
    factor=max(1.1,float(fraction.max()/(1-2*margin_fraction))*1.05)
    first=distance*factor
    if first>max_depth:return []
    targets=np.unique(np.linspace(first,max_depth,3));result=[]
    for target_distance in targets:
        check_cancel()
        desired=pose.copy();desired[:3,3]=center-ray/distance*target_distance
        solution=solve_camera_pose(desired,q)
        if solution is None:continue
        candidate=np.asarray(solution,float)
        if candidate.shape!=(6,) or not np.isfinite(candidate).all() or np.any(candidate<lo) or np.any(candidate>hi):continue
        if not max(lo[0],yaw_bounds[0],q[0]-max_yaw)<=candidate[0]<=min(hi[0],yaw_bounds[1],q[0]+max_yaw):continue
        actual=np.asarray(camera_pose(candidate),float)
        new_distance=float(np.linalg.norm(center-actual[:3,3]))
        if new_distance<=distance:continue
        local=(corners-actual[:3,3])@actual[:3,:3]
        if np.any(local[:,2]<=0):continue
        uv=local@np.asarray(K).T;uv=uv[:,:2]/uv[:,2,None]
        b=np.r_[uv.min(0),uv.max(0)]
        limits=np.array([margin_fraction*w,margin_fraction*h,(1-margin_fraction)*w-1,(1-margin_fraction)*h-1])
        if np.any(b[:2]<limits[:2]) or np.any(b[2:]>limits[2:]):continue
        result.append((candidate,dict(mode='farther_camera_ik',predicted_full_view=True,
            predicted_bounds_px=b.tolist(),camera_distance_before_m=distance,
            camera_distance_after_m=new_distance,camera_translation_m=float(np.linalg.norm(actual[:3,3]-pose[:3,3])))))
    return result
