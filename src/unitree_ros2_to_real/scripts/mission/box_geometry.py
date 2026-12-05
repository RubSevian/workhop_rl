"""Pure RGB-D box plane estimation; no ROS, camera ownership or motor IO."""
import cv2
import numpy as np

def estimate_face(
    depth_mm: np.ndarray, intrinsics: np.ndarray, mask: np.ndarray,
    distortion: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict]:
    """Fit the dominant camera-facing plane inside the segmentation."""
    interior = cv2.erode(mask.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
    rows, cols = np.nonzero(interior & (depth_mm >= 100) & (depth_mm <= 2500))
    if len(rows) < 1000:
        raise ValueError("BOX_DEPTH_INSUFFICIENT")
    rng = np.random.default_rng(42)
    selected = rng.choice(len(rows), min(len(rows), 7000), replace=False)
    pixels = np.column_stack((cols[selected], rows[selected])).astype(float)
    normalized = cv2.undistortPoints(pixels[:, None, :], intrinsics, distortion).reshape(-1, 2)
    rays = np.column_stack((normalized, np.ones(len(pixels))))
    points = rays * (depth_mm[rows[selected], cols[selected], None] / 1000.0)

    best = None
    for _ in range(160):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal /= norm
        if abs(normal[2]) < 0.75:
            continue
        inliers = np.abs((points - a) @ normal) <= 0.005
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.mean() < 0.55:
        raise ValueError("BOX_FACE_PLANE_AMBIGUOUS")
    face = points[best]
    mean = face.mean(axis=0)
    _, _, axes = np.linalg.svd(face - mean, full_matrices=False)
    normal = axes[-1]
    if normal @ mean > 0:
        normal *= -1
    basis = axes[:2]
    coords = np.ascontiguousarray((face - mean) @ basis.T, dtype=np.float32)
    rect = cv2.minAreaRect(coords)
    center_2d, dimensions, _ = rect
    if min(dimensions) < 0.06:
        raise ValueError("BOX_FACE_TOO_SMALL")
    coverage = cv2.contourArea(cv2.convexHull(coords)) / np.prod(dimensions)
    if coverage < 0.78:
        raise ValueError("BOX_FACE_NOT_RECTANGULAR")
    center = mean + np.asarray(center_2d) @ basis
    corners = mean + cv2.boxPoints(rect) @ basis
    quality = dict(depth_points=len(rows), plane_inlier_fraction=float(best.mean()),
                   plane_rms_m=float(np.sqrt(np.mean(((face - mean) @ normal) ** 2))),
                   face_dimensions_m=list(dimensions), rectangle_coverage=float(coverage))
    return center, normal, corners, quality



def candidate_mask(mask, shape):
    if mask is None or np.shape(mask) != tuple(shape):
        return False
    rows, cols = np.nonzero(mask)
    h, w = shape
    return (len(rows) >= 1000 and .3*w < np.median(cols) < .7*w
            and min(rows) > 2 and min(cols) > 2 and max(rows) < h-3 and max(cols) < w-3)
