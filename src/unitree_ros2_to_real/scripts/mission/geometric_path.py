## @file geometric_path.py
# @brief Offline candidate collision grid, independent of command timing.
"""Offline candidate collision grid, independent of command timing.

Not used by execution: equal maximum step does not prove equivalence to the
old sampled collision verdict. Continuous clearance or dense fallback is needed
before using this grid to remove production collision checks.
"""
import numpy as np


## @brief Keep corners and reversals; merge only numerically collinear monotone runs.
# @param points Ordered trajectory or geometry samples used by the stated checker.
# @param tolerance Numerical/measurement allowance in the units of the compared quantity.
# @param cancel_check Cancellation checkpoint invoked between geometry/search stages.
# @return The result produced by `p.copy` after the preceding validation/projection steps. The result
#   produced by `p[sorted(keep)].copy` after the preceding validation/projection steps.
# @throws ValueError when `INVALID_COLLISION_PATH`.
# @throws ValueError when `INVALID_POLYLINE_TOLERANCE`.
def geometric_polyline(points, *, tolerance=1e-12, cancel_check=lambda: None):
    """Keep corners and reversals; merge only numerically collinear monotone runs."""
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=7 or len(p)<2 or not np.isfinite(p).all():
        raise ValueError('INVALID_COLLISION_PATH')
    if not np.isfinite(tolerance) or not 0<=tolerance<=1e-12:
        raise ValueError('INVALID_POLYLINE_TOLERANCE')
    keep={0,len(p)-1};stack=[(0,len(p)-1)];work=0
    while stack:
        cancel_check()
        lo,hi=stack.pop()
        if hi-lo<=1:continue
        work+=hi-lo
        if work>2_000_000:return p.copy() # Bounded simplification, full path fallback.
        delta=p[hi]-p[lo];axis=int(np.argmax(np.abs(delta)))
        block=p[lo:hi+1]
        if delta[axis]==0:
            error=np.max(np.abs(block-p[lo]),axis=1)
        else:
            alpha=(block[:,axis]-p[lo,axis])/delta[axis]
            error=np.max(np.abs(block-(p[lo]+alpha[:,None]*delta)),axis=1)
            if np.any(alpha<0) or np.any(alpha>1) or np.any(np.diff(alpha)<0):
                # Preserve reversals even when all points lie on the same line.
                mid=(lo+hi)//2;keep.add(mid);stack.extend(((lo,mid),(mid,hi)));continue
        i=int(np.argmax(error))
        if error[i]>tolerance:
            mid=lo+i;keep.add(mid);stack.extend(((lo,mid),(mid,hi)))
    return p[sorted(keep)].copy()


## @brief Sample the retained geometric polyline at the configured maximum joint-angle increment.
# @param points Ordered trajectory or geometry samples used by the stated checker.
# @param max_joint_step Maximum joint-coordinate increment in radians between geometric collision samples.
# @param cancel_check Cancellation checkpoint invoked between geometry/search stages.
# @return Tuple of `np.asarray(output)`, `len(path)`.
# @throws ValueError when `INVALID_COLLISION_STEP`.
def geometric_samples(points, max_joint_step=.005, *, cancel_check=lambda: None):
    if not np.isfinite(max_joint_step) or max_joint_step<=0:
        raise ValueError('INVALID_COLLISION_STEP')
    path=geometric_polyline(points,cancel_check=cancel_check)
    output=[path[0]]
    for start,end in zip(path[:-1],path[1:]):
        cancel_check()
        count=max(1,int(np.ceil(np.max(np.abs(end-start))/max_joint_step)))
        if np.array_equal(start,end):continue
        output.extend(start+(end-start)*alpha for alpha in np.linspace(0,1,count+1)[1:])
    return np.asarray(output),len(path)
